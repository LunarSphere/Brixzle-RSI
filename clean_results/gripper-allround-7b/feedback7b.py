"""Camera-only decisions on synthetic features. No hardware interfaces."""

from collections import deque
import math
import numpy as np
from design7b import G
import cycle7 as A
from cycle7 import R
from sight7b import Cameras, assess, seated


class Stop(Exception):
    pass


class Feedback(A.Audit):
    def __init__(self, frames, row, mode, scene, motion):
        super().__init__(frames)
        self.view = Cameras(row)
        self.mode = mode
        self.outer = 0
        self.placing = row["phase"] == "release"
        self.end = scene[1]
        self.load = scene[2] * 0.00981
        self.aim = -6.4 + motion.offset
        self.log = []
        self.features = []
        self.snapshots = {}
        self.reason = None
        self.decision = None
        self.checked = False
        self.place_checked = False
        self.seat_samples = []
        self.last_phase = None
        self.retained = False
        self.settle_step = 0
        self.compensation = np.zeros(2)

    def drive(self, m, d, effort, loaded, yaw=0.0, yaw_gain=0.012):
        w = d.xfrc_applied[self.drone]
        w[:3] = effort
        w[2] += m.body_mass[self.drone] * 9.81 + loaded * self.load
        w[2] = np.clip(w[2], 0.0, 1.177)
        w[:2] = np.clip(w[:2], -0.25 * w[2], 0.25 * w[2])
        w[:3] *= min(1.0, 1.177 / max(np.linalg.norm(w[:3]), 1e-9))
        w[5] = np.clip(-yaw_gain * yaw - 0.0018 * d.qvel[11], -0.0015, 0.0015)
        self.step_and_audit(m, d)

    def put_back(self, m, d):
        """Recovery only. Follow a surveyed return path, never reset either body."""
        home = self.surveys[0] + G.ZERO
        self.phase = "return"
        for delta, seconds in (([0, 0, 186], 1.6), ([0, 0, 12], 1.55)):
            start = d.qpos[7:10].copy()
            travel = (home + delta) * 0.001 - start
            n = round(seconds / R.DT)
            for j in range(n):
                u = (j + 0.5) / n
                point = start + travel * u * u * (3 - 2 * u)
                vel = travel * 6 * u * (1 - u) / seconds
                effort = 12 * (point - d.qpos[7:10]) + vel - d.qvel[6:9]
                yaw = R.Rotation.from_quat(np.roll(d.qpos[10:14], -1)).as_rotvec()[2]
                self.drive(m, d, effort, True, yaw)
        self.phase = "set down"
        for _ in range(300):
            self.drive(m, d, np.array([0.0, 0.0, -0.05]) - d.qvel[6:9], True)
        # Keep the toes unloaded before reversing the insertion stroke.
        for _ in range(175):
            self.abort_step(m, d, 0.0, -0.035)
        for _ in range(540):
            self.abort_step(m, d, -0.014, -0.015)

    def stop(self, m, d, why, loaded=False, engaged=False):
        self.reason = why
        returned = False
        if (
            loaded
            and self.return_enabled
            and (why == "outside stack" or self.paired)
            and self.surveys[0] is not None
        ):
            if why == "seat veto":
                # First clear the lower course vertically with the load attached.
                self.phase = "clear stack"
                for _ in range(720):
                    self.drive(m, d, np.array([0.0, 0.0, 0.085]) - d.qvel[6:9], True)
            self.put_back(m, d)
            returned = True
            loaded = False
        self.retained = loaded
        if engaged:
            self.phase = "backout"
            for _ in range(150):
                if self.square:
                    # Restore the carrier heading while the guides are still in
                    # contact. Use only the carrier attitude, never brick pose.
                    yaw = R.Rotation.from_quat(np.roll(d.qpos[10:14], -1)).as_rotvec()[2]
                    self.drive(m, d, np.array([0.0, 0.0, -0.10]) - d.qvel[6:9], False, yaw, 0.08)
                else:
                    self.abort_step(m, d, 0.0, -0.035)
            for _ in range(540):
                self.abort_step(m, d, -0.014, -0.020 if self.square else -0.015)
        self.phase = "retreat"
        origin = d.qpos[9]
        for _ in range(675):
            self.drive(m, d, np.array([0.0, 0.0, 0.085]) - d.qvel[6:9], loaded)
        self.backout = dict(
            reason=why,
            angle_deg=math.degrees(2 * math.acos(min(1.0, abs(d.qpos[3])))),
            returned=returned,
            withdrawal_mm=float(1000 * (d.qpos[9] - origin)),
            brick_z_mm=float(d.qpos[2] * 1000),
            brick_offset_mm=float(np.linalg.norm(d.qpos[:2] * 1000 - self.start[:2])),
        )
        raise Stop(why)

    def approach(self, m, d, loaded):
        # The target survey is made with a clear view before the approach.
        target = self.surveys[int(loaded)]
        if target is None:
            self.stop(m, d, "survey loss", loaded)
        goal = target + G.ZERO + [0 if loaded else self.aim, 0, 55 if loaded else 88]
        original = self.phase
        self.phase = "check stack" if loaded else "check pickup"
        queue = deque()
        last = None
        observed = []
        limit = 550 if self.mode == "track" else 70
        for i in range(limit):
            if i % 16 == 0:
                pos = self.view.deck(m, d, self.drone)
                queue.append((i, pos))
            if queue and (i - queue[0][0]) * 2 >= self.view.lag:
                read_at, pos = queue.popleft()
                if pos is not None:
                    last = (read_at, pos)
                    observed.append(pos - goal)
            force = -1.1 * d.qvel[6:9]
            if self.mode == "track" and last is not None and i - last[0] <= 65:
                # Estimate lag using local velocity. No direct access to target
                # error or contact state in the position correction.
                delta = (goal - last[1]) * 0.001 - d.qvel[6:9] * (i - last[0]) * R.DT
                force += np.clip(7.0 * delta, -0.075, 0.075)
            self.drive(m, d, force, loaded)
        if len(observed) < 2 or limit - last[0] > 72:
            self.stop(m, d, "deck loss", loaded)
        offset = np.median(observed[-3:], axis=0)
        self.log.append(
            dict(phase=self.phase, first_mm=observed[0].tolist(), last_mm=offset.tolist())
        )
        # This is a veto, never a repositioning command in the residual panel.
        forward_limit = 7 if self.return_enabled else 10
        outside = (loaded and np.linalg.norm(offset[:2]) > 18) or (
            not loaded and (abs(offset[1]) > 8 or not -9 <= offset[0] <= forward_limit)
        )
        # Simulation-only ablation to measure the contacts avoided by the veto.
        if outside and self.mode != "open":
            self.stop(m, d, "outside stack" if loaded else "outside mouth", loaded)
        if not loaded and self.mode == "track":
            self.compensation = (offset - observed[0])[:2]
        self.phase = original

    def sample(self, m, d):
        return self.view.sample(m, d, self.drone, self.brick, G.ZERO)

    def advance(self, m, d):
        if not self.checked:
            self.surveys = [
                self.view.survey(origin, side) for side, origin in enumerate((self.start, self.end))
            ]
            self.checked = True
            if not self.placing:
                self.approach(m, d, False)
        check_phase = "approach" if self.mode != "track" else "settle"
        if self.phase == check_phase and not self.place_checked:
            self.place_checked = True
            self.approach(m, d, True)
        if self.phase == "settle":
            # Reduce yaw stiffness and alternate the direction of settling.
            t = self.settle_step * R.DT
            if self.settle_step % 16 == 0:
                self.seat_samples.append(self.sample(m, d))
            self.settle_step += 1
            d.xfrc_applied[self.drone, 5] = np.clip(-0.0018 * d.qvel[11], -0.0015, 0.0015)
            if 0.60 < t < 1.35:
                d.xfrc_applied[self.drone, 0] += 0.035 * math.sin(8 * math.pi * t)
        if self.phase == "unload" and self.last_phase != "unload":
            count = max(0, len(self.seat_samples) - math.ceil(self.view.lag / 32))
            if not seated(self.seat_samples[:count], self.surveys[1]):
                self.stop(m, d, "seat veto", True)
        if self.phase == "pickup":
            if self.outer == self.proof_start:
                self.initial_z = d.qpos[9]
            if (
                self.proof_start - 80 <= self.outer <= self.proof_start + 120
                and (self.outer - self.proof_start) % 16 == 0
            ):
                self.features.append(self.sample(m, d))
            if self.outer == self.proof_start + 120:
                # True travel is saved only for scoring against the camera.
                self.proof = 1000 * (d.qpos[9] - self.initial_z)
                # Keep the same low proof effort while the delayed camera
                # catches up. Log each timestamp including missed detections.
                for j in range(1, 113):
                    self.abort_step(m, d, 0.0, 0.066)
                    if j % 16 == 8:
                        self.features.append(self.sample(m, d))
                available = self.features[
                    : max(0, len(self.features) - math.ceil(self.view.lag / 32))
                ]
                self.decision = assess(available, paired=self.paired)
                if self.decision != "lift":
                    self.stop(m, d, "visual " + self.decision, engaged=self.decision != "empty")
            self.outer += 1
        elif self.phase != self.last_phase:
            self.snapshots[self.phase] = self.sample(m, d)
        self.last_phase = self.phase
        if self.phase == "reverse" and self.reverse_force:
            for _ in range(3):
                self.abort_step(m, d, -self.reverse_force, -0.015)
        else:
            self.step_and_audit(m, d)

"""G4 ramp replay. Use the original CAD rasterizer and two matched MuJoCo runs."""
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw

from evidence import HERE, load as records
from pickup import Driver, Motion, S, exercise, load
from saddles import C, install, saddle

W, H, FPS = 1280, 720, 25
TEAL = [14, 167, 148]
INK = '#102d40'
MINT = '#72e1c4'
WHITE = '#f4f4ef'
GREY = '#bed2dc'
EMBER = '#fba77c'


def trial():
    groups = records(HERE/'results', 'confirm')
    pair = [groups[name][56] for name in ('soft', 'stiff')]
    left, right = pair
    assert left['config'] == right['config']
    assert left['inputs'] | {'tracking': 2.} == right['inputs']
    assert left['config']['slope'] == .32
    return pair


def pose(row):
    opt = Motion(**row['config'])
    rig = load(row['dt'], opt.slope, True)
    start = rig[2]
    step = Driver.advance
    times, frames = [], []

    def sample(driver, model, data):
        step(driver, model, data)
        times.append(data.time)
        frames.append(data.qpos.copy())

    with patch.object(Driver, 'advance', sample):
        result = exercise(rig, row['inputs'], opt)
    assert result == row['result'], 'Replay endpoints differ from the study'
    q = np.array(frames)
    for col in (0, 7):
        q[:, col:col+3] -= start*.001
    return np.array(times), q


def init():
    # g4_video resolves its compiled rasterizer from the first CLI argument.
    global V, fixed, rails, blade, motion, wing, toe
    import g4_video as V
    V.data()
    replay = Path(sys.argv[1])/'motion.npy'
    if '--preview' in sys.argv and replay.exists():
        motion = np.load(replay)
    else:
        motion = np.array([pose(row)[1] for row in trial()])
        np.save(replay, motion)
    fixed = [V.piece(mesh, V.STEEL) for mesh in V.station[:2]]
    rails = []
    for obj, (name, side, base, x, width) in zip(V.station[2:], C.guides(), strict=True):
        if name == 'saddle':
            installed = C.D.to_mesh(install(saddle(side), side, x))
            rails.append(V.piece(installed, TEAL))
        else:
            fixed.append(V.piece(obj, [132,153,167]))
    # Crop the remote guard to the neighbourhood of its +Y, +X strut.
    from benchmark.geometry import solid
    def section(obj, y):
        m = solid(obj).trim_by_plane([0,1,0],y).to_mesh()
        return V.tm.Trimesh(m.vert_properties[:,:3],m.tri_verts)
    wing = section(V.brick,25)
    toe = section(V.air[2],23)
    blade = V.drone[1].slice_plane([0, 51, 0], [0, 1, 0]).slice_plane([19, 0, 0], [1, 0, 0])


def scene(k, t, mode, size, az=-61):
    q = motion[k][max(0, min(len(motion[k])-1, round(t*500)-1))]
    rot = S.matrix(q[10:])
    center = q[7:10]*1000
    head = center-rot@S.ZERO
    brick = V.piece(V.brick, V.BLUE, q[:3]*1000, S.matrix(q[3:7]))
    if mode == 'section':
        return V.proj([V.piece(wing,V.BLUE,q[:3]*1000,S.matrix(q[3:7])),
                       V.piece(toe,V.COLORS[2],head,rot)],[-10,26,59],30,-100,3,size,(.5,.5))
    if mode == 'ledge':
        return V.proj([rails[-1]], [34.2,65,94], 33, az, 18, size, (.5,.54))
    if mode == 'rail':
        return V.proj([rails[-1], V.piece(blade, [65,82,101], center, rot)],
                      [34.2, 65, 95.5], 27, -74, 11, size, (.50,.50))
    if mode == 'toe':
        parts = [brick]+V.head(head, rot, show_drone=False, screw=None)
        return V.proj(parts, [-10,-26,60], 33, -81, 8, size, (.50,.49))
    if mode == 'station':
        return V.proj(fixed+rails+[brick], [0,0,68], 431, az, 25, size, (.5,.5))
    parts = [brick]+V.head(head, rot)+fixed+rails
    if mode == 'approach':
        return V.proj(parts, [0,0,84], 427, az, 19, size, (.5,.49))
    return V.proj(parts, [2,0,150], 605, az, 12, size, (.5,.48))


def draw_pair(i, headline, note, labels, images, meta):
    canvas = Image.new('RGB', (W,H), INK)
    d = ImageDraw.Draw(canvas)
    def text(x,y,s,size,color='white',bold=False,anchor='lm'):
        d.text((x,y),s,font=V.font(size,bold),fill=color,anchor=anchor)
    text(32,29,'GRIPPER  04     /     REVISED PICKUP STATION',17,MINT,True)
    text(1248,29,meta,17,GREY,True,'rm')
    text(30,77,headline,35,WHITE,True)
    for x, label, view in zip((30,650), labels, images):
        text(x+1,129,label,21,EMBER if 'Stiff' in label else MINT,True)
        canvas.paste(view,(x,155))
    text(32,615,note,23,WHITE)
    text(32,675,'BRIXZLE     /     249',16,MINT,True)
    text(1248,675,'MuJoCo    /    Simulated, uncalibrated contact    /    No flight test',17,GREY,False,'rm')
    d.rectangle([30,706,1250,709],fill='#315064')
    d.rectangle([30,706,30+round(1220*(i+1)/600),709],fill=MINT)
    return canvas


def frame(i):
    size=(600,420)
    def view(mode,t=0,k=0,az=-61):
        return scene(k,t,mode,size,az)
    if i<85:
        return draw_pair(i,'Four sloped supports guide the same fork',
                         'The teal ledges fall 4.48 mm across 14 mm. All four slope toward the forward stop.',
                         ['Station and keyed brick','One ledge   /   17.7° slope'],
                         [view('station',az=-75+i*.32),view('ledge',az=-101+i*.36)],
                         '01     /     CAD GEOMETRY')
    if i<215:
        t=(i-85)*.02+.002
        return draw_pair(i,'The carrier descends into the guides',
                         'Initial error from the approach aim     X +15.3 mm     Y +2.1 mm     Z −13.8 mm',
                         ['Soft XY hold   /   0.4 N/m','Fork entry   /   guards and guides hidden'],
                         [view('approach',t,az=-72),view('toe',t)],
                         f'02     /     TRIAL 56     /     0.5×     /     {t:.2f} s')
    if i<355:
        t=2.6+min(1.088,(i-215)*.008)
        return draw_pair(i,'The fork slides under the wing' if t<3.45 else 'The fork takes up the slack',
                         'A gentle push moves the guard down the slope and the orange toe beneath the blue wing.',
                         ['Guard strut and support   /   detail','Fork and wing   /   cutaway'],
                         [view('rail',t),view('section',t)],
                         f'03     /     TRIAL 56     /     0.2×     /     {t:.2f} s')
    if i<485:
        t=2.45+(i-355)*.01
        mode='section'
        return draw_pair(i,'Same starting error, different position hold',
                         'The soft hold lets the guides steer. The stiff hold leaves the toe above the wing.',
                         ['Soft hold   /   0.4 N/m','Stiff hold   /   2.0 N/m'],
                         [view(mode,t),view(mode,t,1)],
                         f'04     /     MATCHED CUTAWAY     /     0.25×     /     {t:.2f} s')
    t=min(5.04,3.75+(i-485)*.016)
    done=t>=5.04
    return draw_pair(i,'Only the soft hold lifts the brick' if done else 'The carriers lift away from the station',
                     'This pair illustrates the pickup test. Placement and release are outside this replay.',
                     ['Soft hold   /   brick captured','Stiff hold   /   empty fork'],
                     [view('full',t,az=-73),view('full',t,1,az=-73)],
                     '05     /     FINAL POSES' if done else f'05     /     MATCHED LIFT     /     0.4×     /     {t:.2f} s')


def frames(folder):
    for i in range(600):
        im=frame(i)
        if i in (50,130,207,260,339,401,475,570):
            im.save(folder/f'frame-{i}.jpg',quality=92)
        yield im


if __name__ == '__main__':
    init()
    folder=Path(sys.argv[1]).resolve()
    if '--preview' in sys.argv:
        sheet = Image.new('RGB',(1280,1440),INK)
        for j,i in enumerate((50,130,207,260,339,401,475,570)):
            sheet.paste(frame(i).resize((640,360)),(640*(j%2),360*(j//2)))
        sheet.save(folder/'preview.jpg',quality=92)
    else:
        V.write_video(folder/'gripper4-ramp.mp4',frames(folder),FPS)

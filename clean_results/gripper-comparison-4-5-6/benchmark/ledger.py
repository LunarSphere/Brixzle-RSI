"""Independent BOM arithmetic from reviewed G-code and nominal hardware."""
import json
from pathlib import Path
import math

HERE = Path(__file__).resolve().parents[1]
ROD_G_PER_MM = .214 * 28.349523125 / (48*25.4)
FILAMENT = 19.99


def ledger():
    rows = {}
    for n in [1,4,5,6]:
        geom = json.loads((HERE/f'validation/g{n}-geometry.json').read_text())
        project = json.loads((HERE/f'validation/g{n}-project.json').read_text())
        pl = project['plates']
        air = pl[0]['g'] - pl[0]['support_g'] - pl[0]['other_g']
        rod = {1:227.4,4:0,5:222.4,6:222.4}[n]
        ca = {1:.12,4:.10,5:.08,6:.12}[n]
        ballast = 2.92 if n==1 else 0.
        installed = air+.20+rod*ROD_G_PER_MM+ca+ballast
        gross = pl[1]['g'] if n==4 else None
        brick = gross-pl[1]['support_g']-pl[1]['other_g'] if n==4 else geom['stock']['mass_g']
        deck = installed + brick + 2.7
        total = sum(p.get('g',0) for p in pl)
        gross_kg = .001*(37+deck)
        rows[n] = dict(air_print_g=air, rod_mm=rod, rod_g=rod*ROD_G_PER_MM,
                       m2_g=.20, ballast_g=ballast, ca_allowance_g=ca,
                       installed_g=installed, brick_g=brick, brick_gross_g=gross,
                       payload_g=deck-2.7, margin_g=42.7-deck, payload_deck_g=deck, margin_deck_g=40-deck,
                       hover_N=9.81*gross_kg, at_2_m_s2_N=math.hypot(9.81,2)*gross_kg,
                       horizontal_at_5_deg_N=9.81*gross_kg*math.tan(math.radians(5)),
                       max_N=4*.030*9.81, thrust_ratio=.12/gross_kg, nominal_takeoff_g=gross_kg*1000,
                       support_g=sum(p.get('support_g',0) for p in pl), filament_g=total,
                       filament_USD=total*.001*FILAMENT, seconds=sum(p.get('seconds',0) for p in pl),
                       included_plates=[p['plate'] for p in pl if 'g' in p])
    return rows


if __name__=='__main__':
    result=ledger()
    for n,x in result.items():
        print(n,[round(x[k],4) for k in ('installed_g','payload_deck_g','filament_g','seconds','filament_USD')])
    (HERE/'mass-comparison.json').write_text(json.dumps(result,indent=2,allow_nan=False))

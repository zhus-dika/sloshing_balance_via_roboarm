"""Write one explicit case configuration for the UDF and the log checker."""
import argparse
import json
import math
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--rho-operating', type=float, required=True,
                   help='Actual operating density printed by Fluent, kg/m^3; never infer from density spread')
    p.add_argument('--rho-liquid', type=float, default=998.2)
    p.add_argument('--cfd-dt', type=float, default=0.0005)
    p.add_argument('--exchange-period', type=float, default=0.01)
    p.add_argument('--directory', type=Path, default=Path(__file__).resolve().parent)
    a = p.parse_args()
    for name in ['rho_operating','rho_liquid','cfd_dt','exchange_period']:
        v = getattr(a,name)
        if not math.isfinite(v) or (v < 0 if name == 'rho_operating' else v <= 0):
            p.error(f'{name} must be finite and in its physical range')
    count = a.exchange_period/a.cfd_dt
    if abs(count-round(count)) > 1e-8 or round(count) < 1:
        p.error('exchange-period must be an integer multiple of cfd-dt')
    cfg_path = a.directory/'validation_config.json'
    cfg = json.loads(cfg_path.read_text())
    if cfg.get('shell_mass_kg',0) != 0:
        p.error('This setup command configures liquid-only GVM. Configure a combined shell explicitly as documented.')
    cfg.update(operating_density_kg_m3=a.rho_operating, liquid_density_kg_m3=a.rho_liquid,
               cfd_dt_s=a.cfd_dt, exchange_period_s=a.exchange_period,steps_per_exchange=round(count))
    header = f'''/* Explicit values; must match the actual Fluent case. */
#ifndef BOX_CASE_CONFIG_H
#define BOX_CASE_CONFIG_H
#define UDF_RHO_OPERATING ({a.rho_operating:.17g})
#define UDF_SHELL_IN_FEED 0
#define RHO_W ({a.rho_liquid:.17g})
#define UDF_EXCHANGE_STEPS {round(count)}
#endif
'''
    (a.directory/'box_case_config.h').write_text(header)
    cfg_path.write_text(json.dumps(cfg,indent=2,allow_nan=False)+'\n')
    print('Updated box_case_config.h and validation_config.json. Rebuild the UDF.')
    print(f'Operating density = {a.rho_operating:g} kg/m^3. Confirm this is the value used by Fluent.')


if __name__ == '__main__':
    main()

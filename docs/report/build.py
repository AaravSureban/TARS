# Rebuilds the report PDF (with any new photos) and the submission zip.
import os, subprocess, zipfile
here = os.path.dirname(os.path.abspath(__file__))
root = os.path.dirname(os.path.dirname(here))
os.chdir(here)
NAME = 'TARS_ECE395_Final_Report'

subprocess.run(['python', 'make_parts.py'], check=True, stdout=subprocess.DEVNULL)
for _ in range(3):
    r = subprocess.run(['pdflatex', '-interaction=nonstopmode', NAME + '.tex'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
log = r.stdout.decode(errors='replace')
errors = [l for l in log.splitlines() if l.startswith('!')]
if errors or 'Output written' not in log:
    raise SystemExit('PDF build failed:\n' + '\n'.join(errors or log.splitlines()[-10:]))
for ext in ('aux', 'log', 'out', 'toc'):
    if os.path.exists(f'{NAME}.{ext}'):
        os.remove(f'{NAME}.{ext}')

out = os.path.join(root, 'submission')
os.makedirs(out, exist_ok=True)
with open(NAME + '.pdf', 'rb') as a, open(os.path.join(out, NAME + '.pdf'), 'wb') as b:
    b.write(a.read())
items = ['firmware/tars', 'hardware', 'mechanical', 'docs/report']
skip = {'Debug', 'Release', '__pycache__', 'older_versions', 'photos', 'fig', 'tars-backups'}
# Old or extra files that stay in the project folder but not in the zip
skip_files = {'TARS_Revision3_current_parts.csv', 'TARS_parts.xlsx', 'purchasing_BOM.csv', 'selected_board_parts.csv',
              'current_netlist_2026-12-09.xml', 'drc_2026-10-21.json', 'erc_2026-10-21.json', 'tars.kicad_prl', 'fp-info-cache'}
with zipfile.ZipFile(os.path.join(out, 'TARS_ECE395_Project_Files.zip'), 'w', zipfile.ZIP_DEFLATED) as z:
    for it in items:
        for d, ds, fs in os.walk(os.path.join(root, it)):
            ds[:] = [x for x in ds if x not in skip]
            for f in fs:
                if f in skip_files:
                    continue
                p = os.path.join(d, f)
                if it == 'docs/report' and not f.endswith('.pdf'):
                    continue
                z.write(p, os.path.relpath(p, root))
print('Done:', out)

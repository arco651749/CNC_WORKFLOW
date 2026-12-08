export PYTHONIOENCODING=utf-8 CASE_CFG=cfg.json
FC="/c/Program Files/FreeCAD 1.1/bin/freecadcmd.exe"
cd "$(dirname "$0")"
"$FC" 01_generate_toolpath.py 2>&1 | grep -E "surface spiral|wrote|Error|Traceback"
C:/Python312/python.exe 05_postprocess.py out/test01_t01.nc out/test01_t01arc.nc | grep lines_after
"$FC" 02_simulate_cut.py out/test01_t01arc.nc t01arc 2>&1 | grep -E "est time|rapid|Traceback|Error"
"$FC" 03_check_residual.py t01arc 2>&1 | grep -aE "NG|VERDICT|Traceback" 

#!/usr/bin/env python3
"""Make a *copy* of Kalibrot runnable in GNU Octave (applied at image build time;
upstream tracked files are never modified).

Fixes:
 1. MATLAB string-class concatenation  disp("a"+num2str(x))  -> disp(["a", num2str(x)])
    (in Octave "..." is a char array, so '+' is numeric addition / nonconformant error)
 2. string comparisons  solver == "pinv"  -> strcmp(solver,"pinv")
 3. RobotKinematics constructor: the symbolic kinematics (Symbolic Math Toolbox, only
    used by the unused getPose/getDerivs methods) is skipped unless KALIBROT_SYMBOLIC=1.
    Calibration uses the numerical/analytic getPoseNum + getKineDeriv_Ana only.
 4. tests/Calibration_*.m: optional MaxIter override via KALIBROT_MAXITER, plotting disabled (needs Peter Corke's Robotics Toolbox
    SerialLink + sgtitle), 'clear all/clc' removed, results returned as outputs.
"""
import re, sys, pathlib

root = pathlib.Path(sys.argv[1])

def split_top(s, sep='+'):
    parts, depth, cur, inq = [], 0, '', False
    for ch in s:
        if ch == '"':
            inq = not inq
        elif not inq and ch in '([{':
            depth += 1
        elif not inq and ch in ')]}':
            depth -= 1
        if ch == sep and depth == 0 and not inq:
            parts.append(cur); cur = ''
        else:
            cur += ch
    parts.append(cur)
    return parts

def fix_disp(line):
    m = re.match(r'^(\s*)disp\((.*)\)(\s*;?\s*)$', line)
    if not m or '+' not in m.group(2) or '"' not in m.group(2):
        return line
    parts = [p.strip() for p in split_top(m.group(2))]
    if len(parts) == 1:
        return line
    # num2str of a vector may be multi-row after transpose; flatten each piece to a row
    parts = ['strjoin(cellstr(%s)\',\' \')' % p if p.startswith('num2str') else p for p in parts]
    return '%sdisp([%s])%s' % (m.group(1), ', '.join(parts), m.group(3))

def fix_cmp(line):
    line = re.sub(r'([\w.]+)\s*==\s*"(\w+)"', r'strcmp(\1,"\2")', line)
    line = re.sub(r'([\w.]+)\s*~=\s*"(\w+)"', r'~strcmp(\1,"\2")', line)
    return line

for f in ['getModel.m', 'Calibrate.m']:
    p = root / f
    src = p.read_text().splitlines()
    p.write_text('\n'.join(fix_cmp(fix_disp(l)) for l in src) + '\n')

p = root / 'RobotKinematics.m'
s = p.read_text()
old = """            obj.m_DH_params = sym('m_DH_params',[4*n_joints,1]);
            obj.m_q = sym('m_q',[n_joints,1]);
            
            [obj.m_T_sym,obj.m_Dp_sym, ...
                obj.m_Dor1_sym,obj.m_Dor2_sym,obj.m_Dor3_sym,obj.m_Dor4_sym] = getKineSym(obj);"""
assert old in s, 'RobotKinematics constructor not found'
new = "            if ~isempty(getenv('KALIBROT_SYMBOLIC'))\n                pkg load symbolic\n" + old + "\n            end"
p.write_text(s.replace(old, new))

for t in (root / 'tests').glob('Calibration_*.m'):
    s = t.read_text()
    name = t.stem
    s = s.replace('function %s' % name,
                  'function [DH_params_compare,err_DH_params,Info_pinv,Info_qp] = %s' % name, 1)
    s = re.sub(r'^\s*(clear all|close all|clc)\s*$', '', s, flags=re.M)
    s = re.sub(r'options\.Visualize\{1\}\s*=\s*true', 'options.Visualize{1} = false', s)
    # optional iteration cap (the LM loop's stop test lambda>=1e6 can never fire because lambda
    # is clamped at 1e3, so converged runs otherwise spin until MaxIter=1000)
    s = re.sub(r'options\.MaxIter\s*=\s*1000;',
               "options.MaxIter = 1000; if ~isempty(getenv('KALIBROT_MAXITER')), options.MaxIter = str2double(getenv('KALIBROT_MAXITER')); end;", s)
    t.write_text(s)
print('patched', root)

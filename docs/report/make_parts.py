# Makes code.tex (code listing line ranges), pinout.tex and crops.tex for the report.
import re
MAIN = '../../firmware/tars/Core/Src/main.c'
L = open(MAIN, encoding='utf-8').read().split('\n')

def find(p):
    i = next(k for k, l in enumerate(L) if re.match(p, l) and not l.rstrip().endswith(';'))
    j = next(k for k in range(i, len(L)) if L[k].startswith('}'))
    return i + 1 - (1 if L[i-1].startswith('/*') else 0), j + 1

fs = {'Tx': 'static uint8_t Servo_Transmit', 'Accept': 'static void ToF_AcceptSample',
      'ActMove': 'static WalkResult Actuator_Move', 'PwmInit': 'static void Actuator_PWM_Init',
      'Walk': 'static WalkResult RunWalk', 'MoveRel': 'static uint8_t Servo_MoveRelative'}
R = {n: find(p) for n, p in fs.items()}
R['Gait'] = (next(k for k, l in enumerate(L) if 'Gait settings' in l) + 1,
             next(k for k, l in enumerate(L) if 'SERVO_MOVE_TIMEOUT_MS ' in l) + 1)
a, b = R['ActMove']
R['ActLoop'] = (next(k for k in range(a, b) if 'Ramp up the PWM' in L[k]) + 1, b)
a, b = R['Tx']
R['TxPart'] = (next(k for k in range(a, b) if 'GPIO_PIN_RESET' in L[k]) + 1, b)
with open('code.tex', 'w') as f:
    for n, (a, b) in R.items():
        print(n, a, b)
        f.write(f'\\newcommand{{\\code{n}}}[1]{{\\lstinputlisting[firstline={a},lastline={b},caption={{#1}}]{{{MAIN}}}}}\n')

P = {1: ('PC11', 'DEBUG_UART_RX'), 6: ('VBAT', '+3.3V'), 7: ('VREF+', '+3.3V'), 8: ('VDD', '+3.3V'), 9: ('VSS', 'GND'),
     12: ('PF2', 'NRST'), 13: ('PC0', 'IMU_INT1'), 14: ('PC1', 'TOF_INT'), 15: ('PC2', 'TOF_XSHUT'), 16: ('PC3', 'ACT_DIR'),
     17: ('PA0', 'SERVO_LEFT_OE_N'), 18: ('PA1', 'SERVO_RIGHT_OE_N'), 19: ('PA2', 'SERVO_RIGHT_TX'), 20: ('PA3', 'SERVO_RIGHT_RX'),
     21: ('PA4', 'ACT_IPROPI'), 22: ('PA5', 'VBAT_SENSE'), 23: ('PA6', 'ACT_PWM'), 25: ('PC4', 'ACT_FAULT_N'), 26: ('PC5', 'ACT_SLEEP_N'),
     28: ('PB1', 'LIM_UP_OPEN'), 29: ('PB2', 'LIM_DN_OPEN'), 37: ('PA9', 'SERVO_LEFT_TX'), 42: ('PA10', 'SERVO_LEFT_RX'),
     45: ('PA13', 'SWDIO'), 46: ('PA14', 'SWCLK'), 60: ('PB6', 'I2C1_SCL'), 61: ('PB7', 'I2C1_SDA'), 64: ('PC10', 'DEBUG_UART_TX')}
used = {12, 16, 17, 18, 19, 20, 23, 25, 26, 37, 42, 45, 46, 60, 61}
power = {6, 7, 8, 9}
s = [r'\begin{tikzpicture}[x=1cm,y=1cm,font=\sffamily\tiny]', r'\draw[fill=black!8,thick] (0,0) rectangle (8,8);',
     r'\draw[fill=white] (.45,7.55) circle (.12);', r'\node[align=center,font=\sffamily\small\bfseries] at (4,4) {STM32G071RBT6\\LQFP64};']
for n in range(1, 65):
    side, k = divmod(n - 1, 16)
    t = .85 + k * .42
    c = 'orange!45' if n in power else 'green!45' if n in used else 'blue!18' if n in P else 'white'
    nm, fn = P.get(n, ('', ''))
    fn = fn.replace('_', r'\_')
    g = 'black' if fn else 'gray'
    u = 8 - t
    box, num, inn, out = [
        (f'(-.5,{u-.14:.2f}) rectangle (0,{u+.14:.2f})', f'(-.25,{u:.2f})', f'[right] at (0,{u:.2f})', f'[left] at (-.5,{u:.2f})'),
        (f'({t-.14:.2f},-.5) rectangle ({t+.14:.2f},0)', f'({t:.2f},-.25)', f'[rotate=90,right] at ({t:.2f},0)', f'[rotate=90,left] at ({t:.2f},-.5)'),
        (f'(8,{t-.14:.2f}) rectangle (8.5,{t+.14:.2f})', f'(8.25,{t:.2f})', f'[left] at (8,{t:.2f})', f'[right] at (8.5,{t:.2f})'),
        (f'({u-.14:.2f},8) rectangle ({u+.14:.2f},8.5)', f'({u:.2f},8.25)', f'[rotate=90,left] at ({u:.2f},8)', f'[rotate=90,right] at ({u:.2f},8.5)')][side]
    s.append(f'\\draw[fill={c}] {box};\\node[{g}] at {num} {{{n}}};\\node{inn} {{{nm}}};\\node{out} {{{fn}}};')
s.append(r'\end{tikzpicture}')
open('pinout.tex', 'w').write('\n'.join(s))

# Schematic crops in mm on the A1 sheet (left, top, right, bottom)
q = 72 / 25.4
C = {'ctrl': (42.7, 36.8, 174.0, 188.1),
     'sens': (25.3, 219.7, 95.2, 344.9),
     'mag': (104.6, 211.1, 190.9, 253.5),
     'motor': (205.7, 34.5, 295.4, 125.1),
     'batt': (331.8, 33.2, 412.4, 89.6),
     'logic': (430.0, 28.6, 508.0, 77.6),
     'usb': (532.1, 34.7, 663.9, 127.6),
     'act': (691.3, 38.0, 786.3, 130.2),
     'uart': (217.1, 147.0, 345.1, 297.4),
     'spow': (387.8, 157.2, 474.9, 225.2),
     'scap': (387.8, 259.8, 417.8, 286.7),
     'lim': (537.5, 168.2, 646.7, 270.8)}
# White patches that hide the block border or title (fractions of the crop)
M = {'ctrl': [(0.989, 0.64), (0.985, 0.585), (0.89, -0.01), (1.01, -0.01), (1.01, 0.64)], 'batt': [(0.994, 0.351), (0.953, -0.005), (1.006, -0.005), (1.006, 0.351)], 'logic': [(-0.007, 1.01), (0.43, 1.01), (0.43, 0.902), (-0.007, 0.902)], 'uart': [(-0.004, 1.003), (0.222, 1.003), (0.222, 0.938), (-0.004, 0.938)]}
with open('crops.tex', 'w') as f:
    for n, (a, b, c, d) in C.items():
        img = f'\\includegraphics[trim={a*q:.1f}bp {(594-d)*q:.1f}bp {(841-c)*q:.1f}bp {b*q:.1f}bp,clip,#1]{{fig/sch.pdf}}'
        if n in M:
            img = (r'\begin{tikzpicture}\node[inner sep=0] (i) {' + img + r'};\begin{scope}[shift={(i.south west)},x={(i.south east)},y={(i.north west)}]\fill[white] '
                   + '--'.join(f'({x},{y})' for x, y in M[n]) + r'--cycle;\end{scope}\end{tikzpicture}')
        f.write(f'\\newcommand{{\\sch{n}}}[1]{{{img}}}\n')

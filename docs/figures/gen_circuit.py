#!/usr/bin/env python3
"""Generate figures/circuit.tex: ROBU wiring diagram, every part drawn as a top view.

Run from docs/:  python3 figures/gen_circuit.py   (the Makefile does this).
All coordinates are in cm on the final page. Each part is drawn roughly to its
own scale; positions are arranged for clarity, with the front of ROBU at the top.

Confirmed on the robot: every Pi signal pin and what it drives, the servo channels.
Inferred from photographs: power wiring (net labels), the echo voltage divider.
Read from the photographs of 2026-12-28 by wire colour: which L298N input each Pi pin
reaches (see "Wiring check" in robu.tex). The two black wires (ENA, IN4) are told apart
by the pin tests only.
"""
import os

out = []
def emit(s): out.append(s)
def f(v): return f"{v:.3f}".rstrip("0").rstrip(".")
def P(x, y): return f"({f(x)},{f(y)})"
def path(pts): return " -- ".join(P(x, y) for x, y in pts)

# ---------------------------------------------------------------- helpers
def wire(pts, col, style="wire"):
    emit(rf"\draw[{style}={col}] {path(pts)};")

def gnd(x, y, rot=0):
    emit(rf"\begin{{scope}}[shift={{{P(x, y)}}}, rotate={rot}]"
         r"\draw[gndsym] (0,0) -- (0,-0.07) (-0.12,-0.07) -- (0.12,-0.07)"
         r" (-0.075,-0.115) -- (0.075,-0.115) (-0.03,-0.16) -- (0.03,-0.16);\end{scope}")

def flag(x, y, text, col, anchor):
    emit(rf"\node[netflag={col}, anchor={anchor}] at {P(x, y)} {{{text}}};")

def dot(x, y, col):
    emit(rf"\fill[{col}] {P(x, y)} circle (0.045);")

def tag(x, y, text, col, rot=0, anchor="center"):
    emit(rf"\node[wtag, text={col}!85!black, rotate={rot}, anchor={anchor}] at {P(x, y)} {{{text}}};")

def resistor(x, y, vertical):
    rot = 90 if vertical else 0
    emit(rf"\begin{{scope}}[shift={{{P(x, y)}}}, rotate={rot}]"
         r"\draw[fill=resBody, draw=resBody!55!black, line width=0.3pt, rounded corners=0.6pt]"
         r" (-0.22,-0.07) rectangle (0.22,0.07);"
         r"\fill[brown!70!black] (-0.13,-0.07) rectangle (-0.10,0.07);"
         r"\fill[black] (-0.05,-0.07) rectangle (-0.02,0.07);"
         r"\fill[red!80!black] (0.03,-0.07) rectangle (0.06,0.07);"
         r"\fill[yellow!60!brown] (0.13,-0.07) rectangle (0.16,0.07);\end{scope}")

def hpin(x, y):   # a header pin seen from above
    emit(rf"\fill[black!85] ({f(x-0.07)},{f(y-0.07)}) rectangle ({f(x+0.07)},{f(y+0.07)});"
         rf"\fill[pinGold] ({f(x-0.03)},{f(y-0.03)}) rectangle ({f(x+0.03)},{f(y+0.03)});")

# ---------------------------------------------------------------- geometry
# Raspberry Pi 3B, local mm -> cm
PI_X, PI_Y, PI_S = 8.2, 1.8, 0.13
def pix(x): return PI_X + PI_S * x
def piy(y): return PI_Y + PI_S * y
PITCH = 2.54 * PI_S
def pincol(n): return (n - 1) // 2
def colx(c): return pix(8.37) + PITCH * c
Y_ODD, Y_EVEN = piy(51.27), piy(53.81)
def pin(n): return (colx(pincol(n)), Y_ODD if n % 2 else Y_EVEN)
Y_MID = (Y_ODD + Y_EVEN) / 2          # between the two header rows
PAD_R = 0.125

PI_PINS = {
    1: ("cThree", "3.3 V"), 2: ("cFive", "5 V"), 3: ("cServo", "SDA"), 4: ("cFive", "5 V"),
    5: ("cServo", "SCL"), 6: ("cGnd", "GND"), 9: ("cGnd", "GND"), 12: ("cLeft", ""),
    14: ("cGnd", "GND"), 16: ("cSonar", ""), 17: ("cThree", ""), 18: ("cSonar", ""),
    20: ("cGnd", ""), 25: ("cGnd", ""), 29: ("cWheel", ""), 30: ("cGnd", ""),
    31: ("cWheel", ""), 32: ("cRight", ""), 33: ("cRight", ""), 34: ("cGnd", ""),
    35: ("cLeft", ""), 36: ("cLeft", ""), 37: ("cRight", ""), 39: ("cGnd", ""),
}

# PCA9685 servo board, local mm -> cm
PCA_X, PCA_Y, PCA_S = 0.4, 5.6, 0.11
def pcx(x): return PCA_X + PCA_S * x
def pcy(y): return PCA_Y + PCA_S * y
PCA_HDR_X = pcx(59.5)
PCA_HDR = {"GND": pcy(19.05), "OE": pcy(16.51), "SCL": pcy(13.97),
           "SDA": pcy(11.43), "VCC": pcy(8.89), "V+": pcy(6.35)}
def chan_x(ch):
    i = 15 - ch
    return pcx(9 + 2.54 * i + 1.3 * (i // 4))
PCA_ROWS = {"PWM": pcy(23.9), "V+": pcy(21.36), "GND": pcy(18.82)}

# L298N motor driver, local mm -> cm
L_X, L_Y, L_S = 20.55, 4.6, 0.11
def lx(x): return L_X + L_S * x
def ly(y): return L_Y + L_S * y
L_LOGIC = ["ENA", "IN1", "IN2", "IN3", "IN4", "ENB"]
def lpin(name): return (lx(6 + 2.54 * L_LOGIC.index(name)), ly(39.5))
L_TERM = {"+12V": lx(26), "GND": lx(31), "+5V": lx(36)}
L_OUT = {"OUT1": (lx(3.5), ly(27)), "OUT2": (lx(3.5), ly(21)),
         "OUT3": (lx(39.5), ly(21)), "OUT4": (lx(39.5), ly(27))}

# HC-SR04: pins under BCM23 / BCM24 so the wires run straight down
SON_TRIG_X, SON_ECHO_X = pin(16)[0], pin(18)[0]
SON_C = (SON_TRIG_X + SON_ECHO_X) / 2
SON_PINS = {"VCC": SON_C - 1.5 * PITCH, "Trig": SON_TRIG_X,
            "Echo": SON_ECHO_X, "Gnd": SON_C + 1.5 * PITCH}
SON_PIN_Y = 11.8
SON_W, SON_H, SON_BOT = 45 * 0.13, 20 * 0.13, 12.0

# lanes in the wiring channel above the Pi
MOTOR = [  # (pi pin, BCM, colour, L298N input, lane y, label column)
    (12, 18, "cLeft",  "ENA", 10.30, 0),
    (32, 12, "cRight", "IN4", 10.13, 1),
    (33, 13, "cRight", "ENB",  9.96, 2),
    (36, 16, "cLeft",  "IN1",  9.45, 2),
    (37, 26, "cRight", "IN3",  9.62, 1),
    (35, 19, "cLeft",  "IN2",  9.79, 0),
]
TAG_COLS = [16.85, 18.2, 19.55]

# ---------------------------------------------------------------- preamble
emit(r"""% ROBU wiring diagram. GENERATED by figures/gen_circuit.py: edit that, not this file.
\definecolor{cLeft}{HTML}{E8590C}
\definecolor{cRight}{HTML}{A6760A}
\definecolor{cSonar}{HTML}{1C7ED6}
\definecolor{cWheel}{HTML}{2B8A3E}
\definecolor{cServo}{HTML}{7B2CBF}
\definecolor{cFive}{HTML}{C92A2A}
\definecolor{cBat}{HTML}{862E2E}
\definecolor{cThree}{HTML}{D6336C}
\definecolor{cGnd}{HTML}{343A40}
\definecolor{cFree}{HTML}{ADB5BD}
\definecolor{cBoard}{HTML}{2F6B4F}
\definecolor{cPart}{HTML}{6C757D}
\definecolor{pinGold}{HTML}{E0B44C}
\definecolor{resBody}{HTML}{E9D8A6}
\definecolor{svBrown}{HTML}{7A4A2A}
\definecolor{svRed}{HTML}{E03131}
\definecolor{svOrange}{HTML}{F59F00}
\definecolor{ttYellow}{HTML}{FCC419}
\begin{tikzpicture}[
    font=\sffamily,
    wire/.style={draw=#1, line width=0.85pt, rounded corners=1.2pt, line cap=round,
                 preaction={draw=white, line width=2.3pt}},
    mwire/.style={draw=#1, line width=1.25pt, rounded corners=1.5pt, line cap=round,
                  preaction={draw=white, line width=2.8pt}},
    gndsym/.style={draw=cGnd, line width=0.7pt, line cap=round},
    netflag/.style={draw=#1, fill=#1!10, text=#1!75!black, rounded corners=1.2pt,
                    line width=0.4pt, inner sep=0.9pt,
                    font=\sffamily\fontsize{4.6}{5}\selectfont\bfseries},
    wtag/.style={fill=white, inner sep=0.5pt, font=\sffamily\fontsize{4.2}{4.6}\selectfont},
    pl/.style={font=\sffamily\fontsize{3.9}{4.2}\selectfont, inner sep=0.4pt},
    name/.style={font=\sffamily\fontsize{6}{7}\selectfont\bfseries, align=center},
    sub/.style={font=\sffamily\fontsize{4.6}{5.4}\selectfont, align=center},
    part/.style={draw=cPart, line width=0.4pt, fill=cPart!10},
    group/.style={draw=black!45, dashed, line width=0.5pt, rounded corners=4pt},
  ]""")

# ================================================================ group boxes
emit(r"\draw[group] (0.25,11.35) rectangle (17.85,15.0);")
emit(r"\node[sub, anchor=north west, text=black!60] at (0.35,14.95) {\textbf{Pan/tilt head} (front of ROBU)};")
emit(r"\draw[group] (18.35,10.5) rectangle (25.6,15.0);")
emit(r"\node[sub, anchor=north west, text=black!60] at (18.45,14.95) {\textbf{Power} (wiring inferred from photos)};")

# ================================================================ Raspberry Pi board
emit(rf"\begin{{scope}}[shift={{({f(PI_X)},{f(PI_Y)})}}, x={PI_S}cm, y={PI_S}cm]")
emit(r"""  \draw[cBoard, line width=0.8pt, fill=cBoard!7, rounded corners=2.5pt] (0,0) rectangle (85,56);
  \foreach \hx/\hy in {3.5/3.5, 61.5/3.5, 3.5/52.5, 61.5/52.5}
    \draw[cPart, line width=0.4pt, fill=white] (\hx,\hy) circle (1.4);
  \draw[part] (22,25) rectangle (36,39);           \node[pl, text=cPart!90!black] at (29,32) {SoC};
  \draw[part] (69.7,22.4) rectangle (87.1,35.6);   \node[pl, text=cPart!90!black] at (78.4,29) {USB};
  \draw[part] (69.7,40.4) rectangle (87.1,53.6);   \node[pl, text=cPart!90!black] at (78.4,47) {USB};
  \draw[part] (66,2.2) rectangle (87.1,18.3);      \node[pl, text=cPart!90!black] at (76.5,10.2) {Ethernet};
  \draw[part] (6.8,-1.2) rectangle (14.4,4.4);     \node[pl, text=cPart!90!black] at (10.6,7) {PWR (empty)};
  \draw[part] (24.5,-1.5) rectangle (39.5,10);     \node[pl, text=cPart!90!black] at (32,5) {HDMI};
  \draw[part] (50.5,-2) rectangle (56.5,12);       \node[pl, text=cPart!90!black, rotate=90] at (53.5,5) {Audio};
  \draw[part, fill=cPart!35] (43.8,1.5) rectangle (47.2,23.5);
  \node[pl, text=black, rotate=90] at (45.5,12.5) {CSI};
  \draw[part] (1.5,16) rectangle (4.6,38);         \node[pl, text=cPart!90!black, rotate=90] at (3.05,27) {DSI};
  \draw[cGnd, fill=cGnd!88, rounded corners=0.6] (7.0,49.9) rectangle (58.0,55.2);
  \node[name, anchor=west, text=cBoard!80!black] at (9,44.5) {Raspberry Pi 3 Model B};
\end{scope}""")

# camera ribbon (under the camera, over the Pi)
csi_x, rib_y, rib_x = pix(47.2), 4.2, 16.28
emit(rf"\draw[line width=0.64cm, draw=black!35, line join=round] ({f(rib_x)},11.95) -- ({f(rib_x)},{f(rib_y)}) -- ({f(csi_x)},{f(rib_y)});")
emit(rf"\draw[line width=0.58cm, draw=black!7, line join=round] ({f(rib_x)},11.95) -- ({f(rib_x)},{f(rib_y)}) -- ({f(csi_x+0.03)},{f(rib_y)});")
emit(rf"\node[pl, text=black!55, rotate=90] at ({f(rib_x)},6.6) {{camera ribbon cable}};")

# ================================================================ PCA9685 board
emit(rf"\begin{{scope}}[shift={{({f(PCA_X)},{f(PCA_Y)})}}, x={PCA_S}cm, y={PCA_S}cm]")
emit(r"""  \draw[draw=blue!55!black, fill=blue!9, line width=0.8pt, rounded corners=2pt] (0,0) rectangle (62.5,25.4);
  \foreach \hx/\hy in {2.5/2.5, 60/2.5, 2.5/22.9, 60/22.9}
    \draw[cPart, line width=0.4pt, fill=white] (\hx,\hy) circle (1.2);
  \fill[black!85] (27,6) rectangle (35,12);
  \draw[draw=green!40!black, fill=green!45!black!70, line width=0.4pt] (41,0) rectangle (54,6.2);
  \draw[fill=black!25] (44,3) circle (1.7);  \draw[fill=black!25] (51,3) circle (1.7);
  \node[pl, anchor=south] at (44,6.4) {V+};  \node[pl, anchor=south] at (51,6.4) {GND};
  \node[name, anchor=west, text=blue!50!black, align=left] at (4,11.5) {PCA9685\\[-1pt]servo board};
  \node[sub, anchor=west, text=blue!50!black] at (4,6.0) {I\textsuperscript{2}C address 0x40};
\end{scope}""")
for name, y in PCA_ROWS.items():
    emit(rf"\node[pl, anchor=east] at ({f(chan_x(15)-0.16)},{f(y)}) {{{name}}};")
for ch in range(16):
    x = chan_x(ch)
    emit(rf"\node[pl] at ({f(x)},{f(pcy(16.6))}) {{{ch}}};")
for name, y in PCA_HDR.items():
    emit(rf"\node[pl, anchor=east] at ({f(PCA_HDR_X-0.12)},{f(y)}) {{{name}}};")

# ================================================================ L298N board
emit(rf"\begin{{scope}}[shift={{({f(L_X)},{f(L_Y)})}}, x={L_S}cm, y={L_S}cm]")
emit(r"""  \draw[draw=red!55!black, fill=red!10, line width=0.8pt, rounded corners=2pt] (0,0) rectangle (43,43);
  \foreach \hx/\hy in {2.5/2.5, 40.5/2.5, 2.5/40.5, 40.5/40.5}
    \draw[cPart, line width=0.4pt, fill=white] (\hx,\hy) circle (1.3);
  \fill[black!80] (11,12) rectangle (32,32.5);
  \foreach \fx in {12.5,15,...,31} \draw[black!45, line width=0.5pt] (\fx,12.5) -- (\fx,32);
  \fill[black!85] (4.6,38.1) rectangle (20.3,40.9);
  \draw[draw=blue!50!black, fill=blue!60, line width=0.4pt] (23,36.5) rectangle (39,42.6);
  \draw[draw=blue!50!black, fill=blue!60, line width=0.4pt] (0,17) rectangle (7,31);
  \draw[draw=blue!50!black, fill=blue!60, line width=0.4pt] (36,17) rectangle (43,31);
  \foreach \sx/\sy in {26/39.5, 31/39.5, 36/39.5, 3.5/27, 3.5/21, 39.5/21, 39.5/27} {
    \draw[fill=black!20, draw=black!60, line width=0.3pt] (\sx,\sy) circle (1.7);
    \draw[black!60, line width=0.4pt] (\sx-1.1,\sy) -- (\sx+1.1,\sy);
  }
  \node[pl, anchor=north] at (26,35.9) {+12V};
  \node[pl, anchor=north] at (31,35.9) {GND};
  \node[pl, anchor=north] at (36,35.9) {+5V};
  \node[pl, anchor=west] at (7.5,27) {OUT1};  \node[pl, anchor=west] at (7.5,21) {OUT2};
  \node[pl, anchor=east] at (35.5,21) {OUT3}; \node[pl, anchor=east] at (35.5,27) {OUT4};
  \node[name, text=white] at (21.5,24.5) {L298N};
  \node[sub, text=white] at (21.5,19.5) {motor driver};
  \node[sub, text=red!50!black] at (21.5,6.8) {inputs read from photos};
\end{scope}""")
for i, name in enumerate(L_LOGIC):
    x, y = lpin(name)
    emit(rf"\node[pl, rotate=90, anchor=east] at ({f(x)},{f(y-0.17)}) {{{name}}};")

# ================================================================ HC-SR04
sx0 = SON_C - SON_W / 2
emit(rf"\draw[draw=cSonar!60!black, fill=cSonar!22, line width=0.7pt, rounded corners=1.5pt] ({f(sx0)},{f(SON_BOT)}) rectangle ({f(sx0+SON_W)},{f(SON_BOT+SON_H)});")
for cx in (sx0 + 10.5 * 0.13, sx0 + 34.5 * 0.13):
    cy = SON_BOT + 11 * 0.13
    emit(rf"\draw[fill=black!15, draw=black!55, line width=0.6pt] ({f(cx)},{f(cy)}) circle (1.04);"
         rf"\draw[fill=black!45, draw=black!60, line width=0.3pt] ({f(cx)},{f(cy)}) circle (0.78);"
         rf"\foreach \r in {{0.2,0.4,0.6}} \draw[black!30, line width=0.25pt] ({f(cx)},{f(cy)}) circle (\r);")
emit(rf"\draw[fill=black!10, draw=black!50, rounded corners=1pt] ({f(SON_C-0.3)},14.15) rectangle ({f(SON_C+0.3)},14.35);")
emit(rf"\node[name, text=cSonar!50!black] at ({f(SON_C)},13.55) {{HC-SR04}};")
emit(rf"\node[sub, text=cSonar!50!black] at ({f(SON_C)},13.2) {{ultrasonic}};")
for name, x in SON_PINS.items():
    emit(rf"\fill[pinGold] ({f(x-0.035)},{f(SON_PIN_Y)}) rectangle ({f(x+0.035)},{f(SON_BOT+0.12)});")
    emit(rf"\node[pl] at ({f(x)},{f(SON_BOT+0.25)}) {{{name}}};")

# ================================================================ Pi camera
emit(r"""\draw[draw=green!40!black, fill=green!22, line width=0.7pt, rounded corners=1.5pt] (15.03,11.7) rectangle (17.53,14.2);
\foreach \hx/\hy in {15.25/11.92, 17.31/11.92, 15.25/13.98, 17.31/13.98}
  \draw[cPart, line width=0.3pt, fill=white] (\hx,\hy) circle (0.07);
\fill[black!85] (15.86,12.73) rectangle (16.7,13.57);
\draw[fill=black!60, draw=black!30] (16.28,13.15) circle (0.28);
\fill[blue!30!black] (16.28,13.15) circle (0.14);
\fill[resBody!70!black] (15.55,11.72) rectangle (17.01,11.98);
\node[name, text=green!30!black] at (16.28,12.32) {Pi camera};""")

# ================================================================ servos
emit(r"""% tilt servo (9 g, blue)
\draw[draw=blue!50!black, fill=cyan!45!blue!55, line width=0.5pt] (0.46,13.15) rectangle (3.34,13.65);
\draw[draw=blue!50!black, fill=cyan!45!blue!70, line width=0.6pt, rounded corners=1pt] (0.865,12.85) rectangle (2.935,13.95);
\fill[white] (0.62,13.4) circle (0.06); \fill[white] (3.18,13.4) circle (0.06);
\draw[fill=white, draw=black!40, rounded corners=1.5pt] (2.0,13.32) rectangle (2.7,13.48);
\fill[white, draw=black!40] (2.35,13.4) circle (0.13);
\node[sub, anchor=south] at (1.9,13.98) {\textbf{Tilt servo} (9\,g)\ \textperiodcentered\ ch 15};
% pan servo (9 g, blue, the same type)
\draw[draw=blue!50!black, fill=cyan!45!blue!55, line width=0.5pt] (4.51,13.15) rectangle (7.39,13.65);
\draw[draw=blue!50!black, fill=cyan!45!blue!70, line width=0.6pt, rounded corners=1pt] (4.915,12.85) rectangle (6.985,13.95);
\fill[white] (4.67,13.4) circle (0.06); \fill[white] (7.23,13.4) circle (0.06);
\draw[fill=white, draw=black!40, rounded corners=1.5pt] (6.05,13.32) rectangle (6.75,13.48);
\fill[white, draw=black!40] (6.4,13.4) circle (0.13);
\node[sub, anchor=south] at (5.95,13.98) {\textbf{Pan servo} (9\,g)\ \textperiodcentered\ ch 14};""")

# ================================================================ power box
emit(r"""\draw[draw=black!70, fill=yellow!25, line width=0.7pt, rounded corners=2pt] (18.7,11.0) rectangle (20.8,14.3);
\foreach \cy in {11.5,12.3,13.1} \draw[black!25, line width=0.4pt] (18.85,\cy) -- (20.65,\cy);
\node[name, rotate=90] at (19.55,12.65) {Battery pack};
\node[sub, rotate=90] at (20.1,12.65) {6 $\times$ AA NiMH, 7.2\,V, 2800\,mAh};
\node[pl, text=cFive, anchor=east] at (20.78,13.9) {\textbf{+}};
\node[pl, anchor=east] at (20.78,11.4) {\textbf{--}};
\foreach \uy/\lab in {13.65/UBEC 1, 11.95/UBEC 2} {
  \draw[draw=black!70, fill=blue!12, line width=0.6pt, rounded corners=1.5pt] (21.8,\uy) rectangle (23.3,\uy+0.8);
  \node[sub] at (22.55,\uy+0.52) {\textbf{\lab}};
  \node[sub] at (22.55,\uy+0.25) {5\,V, 3\,A};
}""")
# battery + to both UBECs and VBAT net
wire([(20.8, 13.9), (21.3, 13.9)], "cBat")
wire([(21.3, 14.15), (21.3, 10.95), (21.6, 10.95)], "cBat")
wire([(21.3, 14.15), (21.8, 14.15)], "cBat")
wire([(21.3, 12.45), (21.8, 12.45)], "cBat")
dot(21.3, 13.9, "cBat"); dot(21.3, 12.45, "cBat")
flag(21.6, 10.95, "VBAT", "cBat", "west")
wire([(20.8, 11.4), (21.02, 11.4)], "cGnd"); gnd(21.02, 11.4)
for uy, net in ((13.65, "+5V Pi"), (11.95, "+5V servo")):
    wire([(23.3, uy + 0.5), (23.65, uy + 0.5)], "cFive")
    flag(23.65, uy + 0.5, net, "cFive", "west")
    wire([(22.05, uy), (22.05, uy - 0.15)], "cGnd"); gnd(22.05, uy - 0.15)
    wire([(23.05, uy), (23.05, uy - 0.15)], "cGnd"); gnd(23.05, uy - 0.15)

# ================================================================ drive motors and speed sensors
def motor_group(side):
    """side = +1 left wheel (wheel at far left), -1 right wheel (mirrored)."""
    def X(x):  # x measured from the left edge for the left group
        return x if side > 0 else 25.5 - x
    def rect(x0, y0, x1, y1, style):
        a, b = sorted((X(x0), X(x1)))
        emit(rf"\draw[{style}] ({f(a)},{f(y0)}) rectangle ({f(b)},{f(y1)});")
    # tyre with tread
    rect(0.25, 1.8, 1.25, 4.5, "draw=black, fill=black!78, line width=0.5pt, rounded corners=2pt")
    for k in range(13):
        y = 1.95 + k * 0.2
        a, b = sorted((X(0.32), X(1.18)))
        emit(rf"\draw[black!45, line width=0.6pt] ({f(a)},{f(y)}) -- ({f(b)},{f(y)});")
    rect(1.25, 3.08, 1.45, 3.22, "fill=black!35, draw=none")        # axle
    rect(1.45, 2.2, 2.65, 4.4, "draw=ttYellow!55!black, fill=ttYellow, line width=0.6pt, rounded corners=1.5pt")
    rect(1.6, 1.45, 2.5, 2.2, "draw=black!50, fill=black!12, line width=0.5pt, rounded corners=3pt")
    for tx in (1.8, 2.3):
        rect(tx - 0.05, 1.33, tx + 0.05, 1.47, "fill=pinGold!80!black, draw=none")
    rect(2.65, 3.08, 2.8, 3.22, "fill=black!35, draw=none")          # shaft to disc
    rect(2.8, 2.0, 2.9, 4.3, "fill=black!70, draw=none")              # encoder disc, edge-on
    rect(2.62, 2.95, 2.78, 3.55, "fill=black!90, draw=none")         # slot sensor fork
    rect(2.92, 2.95, 3.12, 3.55, "fill=black!90, draw=none")
    rect(3.05, 2.65, 4.7, 3.95, "draw=blue!40!black, fill=blue!62, line width=0.5pt, rounded corners=1pt")
    rect(3.35, 3.55, 3.75, 3.8, "fill=black!85, draw=none")           # LM393
    rect(3.15, 3.0, 3.4, 3.25, "fill=white, draw=black!60")      # trimmer
    wheel = "Left" if side > 0 else "Right"
    lx_ = X(1.95)
    emit(rf"\node[sub, text=black!60, rotate=90] at ({f(lx_)},3.3) {{TT motor}};")
    emit(rf"\node[sub, text=black!60] at ({f(X(3.875))},2.45) {{speed sensor}};")
    emit(rf"\node[name, text=black!75] at ({f(X(3.875))},2.05) {{{wheel} wheel}};")
    return X

XL = motor_group(+1)
XR = motor_group(-1)
SENS = {"VCC": 3.75, "GND": 3.45, "D0": 3.15, "A0": 2.85}
L_SENS_X, R_SENS_X = 4.55, 25.5 - 4.55
for n, y in SENS.items():
    emit(rf"\node[pl, text=white, anchor=east] at ({f(L_SENS_X-0.1)},{f(y)}) {{{n}}};")
    emit(rf"\node[pl, text=white, anchor=west] at ({f(R_SENS_X+0.1)},{f(y)}) {{{n}}};")

# ================================================================ WIRES
# --- servo leads: PCA ch15 -> tilt, ch14 -> pan (brown GND, red V+, orange PWM)
def offset(pts, d):
    """Parallel copy of an orthogonal polyline, d cm to the left of its direction."""
    def normal(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = (dx * dx + dy * dy) ** 0.5
        return (-dy / n * d, dx / n * d)
    segs = [normal(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
    res = []
    for i, (x, y) in enumerate(pts):
        if i == 0 or i == len(pts) - 1:
            nx, ny = segs[0] if i == 0 else segs[-1]
        else:
            (ax, ay), (bx, by) = segs[i - 1], segs[i]
            nx, ny = ax + bx, ay + by      # orthogonal turn: one normal is x, the other y
        res.append((x + nx, y + ny))
    return res

def lead(pts):
    emit(rf"\draw[white, line width=0.22cm, rounded corners=2pt] {path(pts)};")
    for d, col in ((0.05, "svBrown"), (0.0, "svRed"), (-0.05, "svOrange")):
        emit(rf"\draw[{col}, line width=0.6pt, rounded corners=2pt] {path(offset(pts, d))};")
plug_top = pcy(25.1)
lead([(chan_x(15), 12.85), (chan_x(15), plug_top)])
lead([(6.8, 12.85), (6.8, 10.6), (chan_x(14), 10.6), (chan_x(14), plug_top)])
for ch in (15, 14):
    x = chan_x(ch)
    emit(rf"\draw[fill=black!88, draw=black, rounded corners=0.5pt] ({f(x-0.13)},{f(pcy(17.6))}) rectangle ({f(x+0.13)},{f(plug_top)});")

# --- I2C: Pi -> PCA9685
px3, py3 = pin(3); px5, py5 = pin(5)
wire([(px3, py3), (px3, Y_MID), (px3 + PITCH / 2, Y_MID), (px3 + PITCH / 2, 9.55),
      (7.85, 9.55), (7.85, PCA_HDR["SDA"]), (PCA_HDR_X, PCA_HDR["SDA"])], "cServo")
wire([(px5, py5), (px5, Y_MID), (px5 + PITCH / 2, Y_MID), (px5 + PITCH / 2, 9.75),
      (7.65, 9.75), (7.65, PCA_HDR["SCL"]), (PCA_HDR_X, PCA_HDR["SCL"])], "cServo")
tag(8.85, 9.75, r"SCL\,\textperiodcentered\,BCM3\,\textperiodcentered\,pin 5", "cServo")
tag(8.85, 9.55, r"SDA\,\textperiodcentered\,BCM2\,\textperiodcentered\,pin 3", "cServo")
# PCA logic power and ground
wire([(PCA_HDR_X, PCA_HDR["VCC"]), (7.25, PCA_HDR["VCC"])], "cThree")
flag(7.25, PCA_HDR["VCC"], "3V3", "cThree", "west")
wire([(PCA_HDR_X, PCA_HDR["GND"]), (7.2, PCA_HDR["GND"])], "cGnd"); gnd(7.2, PCA_HDR["GND"], 90)
# servo power terminal
wire([(pcx(44), pcy(3)), (pcx(44), 5.3)], "cFive"); flag(pcx(44), 5.3, "+5V servo", "cFive", "north")
wire([(pcx(51), pcy(3)), (pcx(51), 5.35)], "cGnd"); gnd(pcx(51), 5.35)

# --- Pi power pins
for n, net, col in ((2, "+5V Pi", "cFive"), (1, "3V3", "cThree")):
    x, y = pin(n)
    wire([(x, y), (8.95, y)], col)
    flag(8.95, y, net, col, "east")
x39, y39 = pin(39)
wire([(x39, y39), (x39, y39 - 0.38)], "cGnd"); gnd(x39, y39 - 0.38)

# --- HC-SR04
wire([(SON_PINS["Trig"], SON_PIN_Y), pin(16)], "cSonar")
wire([(SON_PINS["Echo"], SON_PIN_Y), pin(18)], "cSonar")
node_y = 10.8
wire([(SON_PINS["Echo"], node_y), (13.0, node_y)], "cGnd"); gnd(13.0, node_y)
resistor(SON_PINS["Echo"], 11.25, True)
resistor(12.47, node_y, False)
dot(SON_PINS["Echo"], node_y, "cSonar")
emit(rf"\node[pl, anchor=west] at ({f(SON_PINS['Echo']+0.1)},11.2) {{R1}};")
emit(rf"\node[pl, anchor=south] at (12.47,{f(node_y+0.08)}) {{R2}};")
emit(rf"\node[pl, anchor=west, align=left, text=black!70] at (13.2,{f(node_y+0.02)}) {{echo voltage divider\\(one resistor visible,\\probably 4.7\,k$\Omega$)}};")
wire([(SON_PINS["VCC"], SON_PIN_Y), (SON_PINS["VCC"], 11.55), (SON_PINS["VCC"] - 0.2, 11.55)], "cFive")
flag(SON_PINS["VCC"] - 0.2, 11.55, "+5V Pi", "cFive", "east")
wire([(SON_PINS["Gnd"], SON_PIN_Y), (SON_PINS["Gnd"], 11.62)], "cGnd"); gnd(SON_PINS["Gnd"], 11.62)
tag(SON_PINS["Trig"], 9.62, r"BCM23\,\textperiodcentered\,pin 16", "cSonar", 90)
tag(SON_PINS["Echo"], 9.62, r"BCM24\,\textperiodcentered\,pin 18", "cSonar", 90)

# --- Pi -> L298N (lanes)
for n, bcm, col, target, lane, tcol in MOTOR:
    x, y = pin(n)
    pts = [(x, y)]
    if n % 2:                       # inner-row pin: step out between the rows
        pts += [(x, Y_MID), (x + PITCH / 2, Y_MID)]
        x += PITCH / 2
    tx, ty = lpin(target)
    pts += [(x, lane), (tx, lane), (tx, ty)]
    wire(pts, col)
    if n == 12:
        tag(x, 9.62, rf"BCM{bcm}\,\textperiodcentered\,pin {n}", col, 90)
    tag(TAG_COLS[tcol], lane, rf"BCM{bcm}\,\textperiodcentered\,pin {n}", col, 0, "west")

# --- L298N power
x12 = L_TERM["+12V"]
wire([(x12, ly(39.5)), (x12, 9.62)], "cBat"); flag(x12, 9.62, "VBAT", "cBat", "south")
xg = L_TERM["GND"]
wire([(xg, ly(39.5)), (xg, 9.85), (xg + 0.4, 9.85)], "cGnd"); gnd(xg + 0.4, 9.85)

# --- motors (L298N outputs -> motor tabs)
o1, o2, o3, o4 = (L_OUT[k] for k in ("OUT1", "OUT2", "OUT3", "OUT4"))
wire([o1, (19.85, o1[1]), (19.85, 0.45), (2.3, 0.45), (2.3, 1.4)], "cLeft", "mwire")
wire([o2, (20.05, o2[1]), (20.05, 0.30), (1.8, 0.30), (1.8, 1.4)], "cLeft", "mwire")
wire([o3, (25.35, o3[1]), (25.35, 0.45), (23.7, 0.45), (23.7, 1.4)], "cRight", "mwire")
wire([o4, (25.5, o4[1]), (25.5, 0.30), (23.2, 0.30), (23.2, 1.4)], "cRight", "mwire")

# --- wheel speed sensors
x29, y29 = pin(29)
wire([(x29, y29), (x29, 7.4), (13.6, 7.4), (13.6, 0.75), (5.2, 0.75), (5.2, SENS["D0"]),
      (L_SENS_X, SENS["D0"])], "cWheel")
x31, y31 = pin(31)
wire([(x31, y31), (x31, 7.0), (14.55, 7.0), (14.55, 1.0), (20.45, 1.0), (20.45, SENS["D0"]),
      (R_SENS_X, SENS["D0"])], "cWheel")
tag(13.6, 5.6, r"BCM5\,\textperiodcentered\,pin 29", "cWheel", 90)
tag(14.55, 6.0, r"BCM6\,\textperiodcentered\,pin 31", "cWheel", 90)
for sx, d in ((L_SENS_X, +1), (R_SENS_X, -1)):
    wire([(sx, SENS["VCC"]), (sx + d * 0.35, SENS["VCC"]), (sx + d * 0.35, 4.1)], "cThree")
    flag(sx + d * 0.35, 4.1, "3V3", "cThree", "south")
    wire([(sx, SENS["GND"]), (sx + d * 0.25, SENS["GND"])], "cGnd")
    gnd(sx + d * 0.25, SENS["GND"], 90 if d > 0 else -90)

# ================================================================ pins on top of the wires
for n in range(1, 41):
    x, y = pin(n)
    col = PI_PINS.get(n, (None,))[0]
    shape = "rectangle, rounded corners=0.5pt, minimum size=0.235cm" if n == 1 else "circle, minimum size=0.25cm"
    if col:
        emit(rf"\node[{shape}, inner sep=0pt, fill={col}, draw={col}, text=white, "
             rf"font=\sffamily\fontsize{{3.3}}{{3.5}}\selectfont\bfseries] at {P(x, y)} {{{n}}};")
    else:
        emit(rf"\node[{shape}, inner sep=0pt, fill=white, draw=cFree, line width=0.3pt, text=cFree!70!black, "
             rf"font=\sffamily\fontsize{{3.3}}{{3.5}}\selectfont] at {P(x, y)} {{{n}}};")
for ch in range(16):
    if ch in (14, 15):
        continue
    for y in PCA_ROWS.values():
        hpin(chan_x(ch), y)
for y in PCA_HDR.values():
    hpin(PCA_HDR_X, y)
for name in L_LOGIC:
    hpin(*lpin(name))
for y in SENS.values():
    hpin(L_SENS_X, y); hpin(R_SENS_X, y)

emit(r"\end{tikzpicture}")

here = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(here, "circuit.tex"), "w") as fh:
    fh.write("\n".join(out) + "\n")

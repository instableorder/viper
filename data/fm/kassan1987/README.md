# Digital flight control system (Kassan 1987)

Source: Kassan, M. W., "F-16 Simulator for Man-in-the-Loop Testing of
Aircraft Control Systems (SIMTACS)", MS thesis AFIT/GE/ENG/87D-30, Air Force
Institute of Technology, December 1987, DTIC ADA189675, approved for public
release, distribution unlimited
(https://apps.dtic.mil/sti/citations/ADA189675).

Figures 3.1 to 3.5 of the thesis reproduce the General Dynamics functional
block diagrams of the F-16 digital flight control system (drawings 16DFCS5003
to 16DFCS5007, full scale development, with the Block 25 flight control
diagram of 07/83 as the baseline). Only these drawings are transcribed here.
The simplified control laws of the thesis itself (one flight condition) and
its simulator plots are not used.

Each drawing is a fold-out reduced to two PDF pages of a 300 dpi one-bit
scan, so small digits are often doubtful. Rules for this folder:

- `page` is the PDF page.
- `figure`: read from the drawing without doubt.
- `published`: confirmed by a second statement in the drawing.
- `review`: best reading of a doubtful value. The note says what it is
  checked against. A doubtful value that changes how the jet flies is not
  used until a second public source confirms it; the note then says
  "not used" and names the value the model takes instead.

| File | Drawing | PDF pages |
| --- | --- | --- |
| `dfcs_mixer_actuators.csv` | 16DFCS5007 control surface mixer, integrated servoactuators, leading-edge flap drive | 48, 49 |
| `dfcs_roll.csv` | 16DFCS5005 lateral-directional control and 16DFCS5006 its gain functions (so far: roll command prefilter N25, CAT III roll limit) | 44 to 47 |

Open readings in the mixer drawing: the rate limits of the horizontal tail
(50 or 60 deg/s) and flaperon (possibly 52 deg/s) servoactuators, and the
horizontal tail command limits and travel (+24.75, -21.00, travel 21 deg).

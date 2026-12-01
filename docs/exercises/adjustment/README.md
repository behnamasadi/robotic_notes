# Exercises for the Adjustment & Reliability series

One notebook per video of the series *least squares as the surveyors built it: how sure, how
checked, how to design the measurement* (3 videos). Watch the video, then work through its
notebook. Each has a few exercises: a calculation by hand whose answer is a number the video says,
a short proof, and a little code on the same simulation the video uses.

**Try each exercise before opening its solution.** Solutions are folded under *Solution*; every
number in them is printed by code in the notebook, not typed.

**Notation** is the geodetic one of the series' sources (Baarda 1968, Förstner 1983, Teunissen's
*Testing theory*, Niemeier's *Ausgleichungsrechnung*), not the factor-graph series' J and r:
observations $l$, design matrix $A$, unknowns $\hat x$, residuals $v$, weights $P = Q_{ll}^{-1}$,
redundancy matrix $R = I - A(A^\top PA)^{-1}A^\top P$ and redundancy numbers $r_i = R_{ii}$.
**$r$ is the redundancy number, never the residual.** In video 2, $w$ is the misclosure of the
condition equations, not video 1's test statistic. Each notebook writes its symbols out in words.

**Code.** numpy, scipy and matplotlib. Each notebook is self-contained: its setup cell builds the
video's simulation with the video's seed. The exercises ask you to write the pieces yourself first.

**Data.** Simulated, and labelled so: video 1's UWB room (four anchors at the corners of a
20 × 15 m room, three tags, nine ranges at σ 5 cm, with the corridor beyond it), the levelling
network, the 12-point line and the planar hand–eye case of video 2, and the motion-capture volume of
video 3. One real set: the INTEL pose graph, [`data/slam/input_INTEL_g2o.g2o`](../../../data/slam/input_INTEL_g2o.g2o)
in this repository, read by notebook 1 (notebook 2 uses only its counts).

| # | Video | Exercises | Notebook |
|---|---|---|---|
| 1 | How Big Must an Outlier Be Before Least Squares Can See It? Redundancy, Data Snooping and the Minimal Detectable Bias | 8 | [01_least_squares_reliability_exercises.ipynb](01_least_squares_reliability_exercises.ipynb) |
| 2 | The Three Forms of Least Squares: Parametric, Condition Equations, and Gauss–Helmert | 9 | [02_least_squares_three_forms_exercises.ipynb](02_least_squares_three_forms_exercises.ipynb) |
| 3 | Pre-analysis: Design the Measurement Before You Take It | 8 | [03_pre_analysis_exercises.ipynb](03_pre_analysis_exercises.ipynb) |

After video 3 the path goes on to the nonlinear least squares series, *IRLS and the
Black–Rangarajan duality: a robust loss is a reweighted least squares*.

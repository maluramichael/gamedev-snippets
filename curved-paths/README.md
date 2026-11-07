# curved-paths

A road needs two things from its centre line: an edge at a fixed distance on both sides, and a way to drive along it at a
constant speed. Three handles define the line: P0, a direction handle C and P1. As a quadratic Bezier curve it passes through
P0 and P1 and is pulled towards C. As a circular arc it starts at P0 heading towards C and ends at P1.

Orange is the easy way: shift the control points for the edges, step the curve parameter t evenly for the car and the dots.
Teal is the way that holds up: offset along the normal at every t, and step the distance evenly (through a length table on
the Bezier curve, directly on the arc). The panel shows the numbers: how far the edges are off the wanted width, and the
speed range of the car that steps t. On the arc both ways give the same road, because the offset of an arc is an arc and
angle times radius is the distance. The chips switch the curve, the number of segments N for the Bezier length table and
the sampled edge, and the road width. Drag the handles to a tight turn and a wide road to see the inner edge fold or an arc
collapse. If P1 lies behind P0 no arc fits, and the demo says so. The geometry is in `logic.hpp` and covered by `test.cpp`.

The chip `L Racing line` asks a second question: which line through the road is the fastest? The road is cut into samples
with a straight run-in and run-out, and a small search moves a smooth line sideways across it. Every candidate is timed with
a simple car: the corner speed is `sqrt(grip * radius)`, capped at the top speed, then a backward pass for braking and a
forward pass for acceleration. The panel shows the lap time of the centre line, of the shortest line (a taut string pulled
tight inside the road) and of the fastest line, which is colored by speed. The shortest line is not the fastest: it cuts so
close to the apex that the radius, and with it the corner speed, drops. On a gentle arch the two are nearly the same, in a
tight turn the fast line swings wide, brakes late and gets back on the throttle earlier. The search runs one sweep per frame,
so the line settles for a moment after a handle moves. The model has no tyres, no weight transfer and no slip: it is a first
answer, not a simulator.

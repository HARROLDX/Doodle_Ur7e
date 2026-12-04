# Doole_ur7e

[简体中文](README.md) · **English**

**UC Berkeley · EECS 106A Final Project · Introduction to Robotics**

Doole_ur7e is a robotic drawing system that turns a digital image into pen strokes on paper. A UR7e holds the pen, a wrist-mounted Intel RealSense D435i detects four ArUco markers on the sheet, and ROS 2 Humble with MoveIt translates the drawing into robot motion.

**[Project website](https://baymax-draws-berkeley.xiaharrold2004.chatgpt.site/)**

## Drawing the Mona Lisa

The UR7e draws the portrait in 73 strokes. The 35-second film includes the original spoken request and the complete drawing at 21.1× speed.

[![Play the Mona Lisa hardware demo](docs/assets/mona-lisa-cover.jpg)](https://baymax-draws-berkeley.xiaharrold2004.chatgpt.site/media/portrait-chapter.mp4)

[Play the Mona Lisa hardware demo](https://baymax-draws-berkeley.xiaharrold2004.chatgpt.site/media/portrait-chapter.mp4) · [Video in this repository](docs/assets/mona-lisa.mp4)

## From Image to Paper

1. **Prepare an image.** Choose a local image or use the optional Baymax interface to generate and confirm one. The system extracts contours and turns them into a sequence of drawing strokes with pen lifts between them.
2. **Locate the drawing area.** The wrist camera detects four ArUco markers on an A4 sheet. The system estimates the paper pose in the robot base frame and maps the strokes into the central 120 × 120 mm drawing area.
3. **Plan and draw.** The system converts the strokes into pen-tip targets and adds approach and lift motions. MoveIt plans the full trajectory and checks it for collisions, then the UR trajectory controller executes it.

## Drawing from the saved start

The arm returns to the saved six-joint pose before each drawing. The camera then samples all four markers across 12 frames to update the paper position and heading. The planner centers the strokes inside the marker square and uses quintic interpolation for smoother starts and stops.

On December 3, 2026, the UR7e completed the 73-stroke *Mona Lisa* trajectory. The execution report records 499 trajectory points, full Cartesian path coverage and a planned duration of 9 min 7 s. The largest observed paper-corner height difference was 2.06 mm, within the 3 mm tolerance. The lab guide covers the 4 mm contact correction used for this trial and the recording procedure. [Hardware guide (Chinese)](START.md)

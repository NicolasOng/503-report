# Learning Robotics with Duckiebots
I took a course that taught robotics with hands-on experience using the Duckiebot platform. This is a summary of what I learned in that course.

Useful Resources:

- [CMPUT 503 code repo](https://github.com/NicolasOng/CMPUT503) — all the code our group wrote over the semester
- [Grad report](https://github.com/NicolasOng/503-grad-report/blob/main/index.md) — my graduate project for the course
- [Martin's reports](https://sites.google.com/ualberta.ca/cmput503-mamclare/exercises/exercise-2) — Martin's site for the course, where we hosted our reports
- [Truong's reports](https://truonggiangpham-1.github.io/412-projects/) — unsubmitted reports from the other member of our group
- [My reports](https://sites.google.com/ualberta.ca/nicolasong-cmput503/) — where I posted my reports. Only exercise 1 since Martin's reports were the official ones

## Setup
To use the Duckiebot platform:
- I installed Ubuntu, Python, Docker, and the Duckietown Shell
- I made accounts with Github, Docker, and Duckietown

We use the Duckietown account to use the Duckietown Shell and log in to the Duckiebot's dashboard. We connect to the dashboard via the browser; in our case with csc22946.local.

![Dashboard Screenshot](resources/2025-01-27%20dashboard.png)

Keyboard controls can be used to control the bot. This can be seen in the dashboard screenshot.

We also calibrate the Duckiebot's wheels and camera.

Sometimes one wheel motor spins slower than the other, which makes the bot drift to the left or right (We were using Duckiebot model DB21M, which is a differential wheeled robot). To fix this, we adjust the bot's "trim" value.

To calibrate the camera, we run the intrinsic and extrinsic calibration process. This straightens the camera image, which is useful for later image processing and computer vision tasks.

![Distorted](resources/2025-04-25%20distorted.png)

![Undistorted](resources/2025-04-25%20undistorted.png)

For more details, see the **Software Setup** and **Duckiebot Operations** sections of [The Duckiebot Operation Manual](https://docs.duckietown.com/daffy/opmanual-duckiebot/intro.html).

## Robot Operating System (ROS)
Duckiebots use ROS to run its processes. There are a few important concepts in ROS:
- Nodes: These are processes in the robot that run independently of each other.
- Messages: Nodes communicate with each other using messages.
- Topics: One method of communication between nodes; publishers publish messages to a topic while subscribers read messages posted to the topic.
- Services: Another method of communication between nodes; servers provide a service while clients request the service. Messages are used to make and respond to requests.
- ROS Bags: We use this to log the messages posted to topics.

For example, there is a node on the Duckiebot called `/led_emitter_node` which controls the color and intensity of the bot's LEDs. This node subscribes to the topic `/led_emitter_node/led_pattern`. By creating a node that publishes `LEDPattern` messages to this topic, we can tell the `/led_emitter_node` what colors to set the LEDs.

## Odometry
Localization is the act of determining the position/pose of your robot. A robotic arm would estimate the current translation/rotation of all its joints. In our case, with a simple two wheeled robot, we want to estimate the Duckiebot's $x, y$ position/coordinate and its orientation/heading ($\theta$).

To do this, we perform odometry: the process of using data from motion sensors to estimate a robot's change in position over time.

Errors from the wheel encoders (e.g. wheel slippage or uneven terrain) will accumulate each time we update our estimate of the robot's position. When odometry is performed without external references (like GPS or landmarks) to verify its position, it's called dead reckoning.

There are many localization techniques that fix the error accumulation issue, but we didn't implement these. Besides the previously mentioned GPS and landmarks, there is most notably SLAM (Simultaneous Localization And Mapping).

### Performing Odometry on Duckiebots
To perform odometry on Duckiebots, we use the wheel encoders to estimate change in position. 

Wheel encoders encode the amount of "ticks" a wheel has turned since turning on the robot. In the Duckiebot's case, a single tick is 1/135 of a full rotation of the wheels. If both wheels turned the same amount of ticks in a small time period, the bot likely went straight. If only one wheel turned, the bot likely turned.
#### The Math
We start by assuming the bot is at 0, 0, with a heading of 0.
We then use the wheel encoder readings to estimate the next position of the bot.

More specifically, we want to estimate:
- $\dot{x}$: how far forward the bot moved
- $\dot{\theta}$: how much the bot turned

To estimate these we define:
- $r_r$ / $r_l$ : the radius of the right/left wheel
- $l_r$ / $l_l$ : the distance between the center of the bot and the right/left wheel
- $\dot{\phi}_r$ / $\dot{\phi}_l$ : the distance the right/left wheel turned in radians. Measurement from the wheel encoders.

Then use the following formula:

```math
\begin{bmatrix}
\dot{x}\\
\dot{y}\\
\dot{\theta}
\end{bmatrix}
=
\begin{bmatrix}
\frac{r_r\dot\phi_r}{2}+\frac{r_l\dot\phi_l}{2}\\
0\\
\frac{r_r\dot\phi_r}{2l_r}-\frac{r_l\dot\phi_l}{2l_l}
\end{bmatrix}
```

Note that we don't calculate $\dot{y}$ because differential drive robots can't move sideways.

With the change in $x$ and $\theta$, we can then estimate the change in robot's position:

```math
\begin{aligned}
\theta_{t+1} &= \theta_t + \dot{\theta} \cdot \Delta t\\
x_{t+1} &= x_t + \dot{x} \cdot \Delta t \cdot \cos(\theta_t)\\
y_{t+1} &= y_t + \dot{x} \cdot \Delta t \cdot \sin(\theta_t)
\end{aligned}
```

To get $\dot{\phi}$, we use $\dot{\phi} = 2\pi\frac{\text{ticks}}{\text{total}}$.
#### The Implementation Details
To implement this in the Duckiebot, we create a new node `odometry`. 

This node subscribes to the `/left_wheel_encoder_node/tick` and `/right_wheel_encoder_node/tick` topics, which are published to by the `/left_wheel_encoder_node` and `/right_wheel_encoder_node` nodes. These topics are where the wheel encoders publish their measurements of how much the wheels have rotated.

The `odometry` node saves every tick amount internally. It runs a loop ~10 times per second that compares the currently saved amount of ticks to the amount saved during the last loop, and uses the difference to estimate the robot's movement, then position.

The `odometry` node then publishes its velocity/position estimations to a new topic that can be used by other nodes.

Does the Duckiebot have a built-in odometry node? We investigated the nodes that publish to/from the wheel encoder nodes and found the following:

![Duckiebot Odometry](resources/2025-02-20%20Duckiebot%20Odometry.png)

To summarize, yes the Duckiebot has a built-in pose node `/velocity_to_pose_node/pose`. However, it uses the wheel commands to estimate pose - not the actual wheel ticks from the wheel encoders. This means if you tell the bot to move straight, but its left wheel is stuck on a rock, the pose node will say the bot moved straight perfectly while the wheel encoders will say the left wheel didn't turn while the right wheel did.

Also note how to drive the wheels. There are two options:
- Publish the velocity you want for each wheel to `/wheels_driver_node/wheels_cmd`
- Publish the velocity you want for the bot's forward/linear and rotational movement to `/car_cmd_switch_node/cmd`.

Note that any command sent to `/wheels_driver_node/wheels_cmd` is not captured in the `/velocity_to_pose_node/pose` node. Also, you can convert between the two different types of velocity using the formula from the math section.

#### The Applications
The Duckiebot motors are unreliable - if you tell it to go straight for a number of seconds, the bot will usually drift left or right (even after calibrating the trim), and travel a different distance each attempt.

Here are a few tasks we implemented that were helped by subscribing to our `odometry` topic:
- Travel forwards and backwards for 1.25m
- Turn 90 degrees clockwise then counter-clockwise.
- Travel forwards 1m, rotate 90 degrees, reverse 0.5m
- Figure 8: Drive in one circle, then the opposite circle
- Drive in a "D" shape (see video below)

[![Driving a "D" shape with odometry](https://img.youtube.com/vi/qZsg3_Wzm5E/mqdefault.jpg)](https://www.youtube.com/watch?v=qZsg3_Wzm5E)  
▶ [Driving a "D" shape with odometry — watch on YouTube](https://www.youtube.com/watch?v=qZsg3_Wzm5E)

While our `odometry` node can estimate the bot's position, it is unable to correct the bot if it makes any errors.

We are also able to record all the messages published to our `odometry` topic in a ROSbag, then plot the robot's movements. For example, here is the robot's movements when performing the D maneuver from the video above:
![D graph w arrows and speed](resources/2025-02-18%20d%20graph%20w%20arrows%20and%20speed.png)

## PID Controllers
To correct the bot's mistakes, we need to use a controller. Controllers monitor the environment/bot and adjust the bot's actions if it makes errors. We implemented PID controllers.

A PID controller (Proportional-Integral-Derivative) is a popular type of controller. It calculates the error between a target and observed measure, then applies a correction based on three components:
- Proportional (P), which reacts to the current error
- Integral (I), which addresses accumulated past errors (common with constant forces)
- Derivative (D), which anticipates future errors based on the rate of change (reduces oscillation).
Each of these components have gains that need to be tuned (Kp, Ki, Kd).

For example, we could paint a red dot on the wall in front of our Duckiebot. We set the PID controllers to "target" having the red dot in the center of the Duckiebot's camera. Every frame, the controllers measure the error - how far the red dot is from the center of the camera. It then uses this error to decide how to turn. For example, if the red dot is to the left of the center, the controller can turn the bot left towards the red dot. In this way, we can get the robot moving in a straight line.

More formally, PID controllers use the following equation to decide its actions:

```math
u(t) = K_p e(t) + K_i \int_0^t e(\tau)\, d\tau + K_d \frac{d}{dt} e(t)
```

In our project, rather than following a red dot, we use controllers to perform lane following. To do this, we need to use computer vision.

### PID + Odometry
Another thing I tried doing was combining controllers + odometry. Rather than aligning an external landmark detected by the camera (eg the red dot), the bot would attempt to align itself to a line according to its odometry. I tried it with an arc/circle, as this could generalize to a straight line. I got some good results, and I think it would have worked better with a much larger arc (or with a straight line). With the tight arc I was testing with, the bot was too unstable.

![12 bot path](resources/2025-04-19%2012%20bot%20path.png)

![16 bot path](resources/2025-04-19%2016%20bot%20path.png)

![19 bot path](resources/2025-04-19%2019%20bot%20path.png)

## Computer Vision
Computer vision is a large field with many techniques. In this project, we focus on a small but practical set of techniques.

We use `opencv` for all our computer vision operations.

### Color Detection
A lot can be done with color detection. The general flow is as follows:

First, you define a range of colors to detect in the image. In our case, we use HSV. For example, a good range for red would be:
- Hue: 0 to 20 (Hue has a range of 0 to 180)
- Saturation: 127 to 255 (Saturation has a range of 0 to 255)
- Value: 127 to 255 (Value has a range of 0 to 255)

With an image, you then look for pixels within that range.
![Red mask](resources/2025-04-26%20red%20mask.png)

With this color mask, we can then find the bounding boxes containing a single blob of red above a certain area.
![Red detection](resources/2025-04-26%20red%20detection.png)

Some tasks we were able to do with just color detection:
- Stop at [red](https://www.youtube.com/watch?v=AlpJK_24MrE)/[blue](https://www.youtube.com/watch?v=Px4s3EMchpA)/[green](https://www.youtube.com/watch?v=OXZqQ6o4tH0) lines
- Wait for pedestrians

[![Color detection tasks in action](https://img.youtube.com/vi/9dyl51rA_cE/mqdefault.jpg)](https://www.youtube.com/watch?v=9dyl51rA_cE)  
▶ [Color detection tasks in action — watch on YouTube](https://www.youtube.com/watch?v=9dyl51rA_cE)

### Apriltag Detection
Apriltags are similar to QR codes, but intended specifically for robotics and computer vision applications. Each apriltag has a unique id, and is easy to detect in images. Here is a video showing our Duckiebot detecting apriltags.

[![Detecting apriltags](https://img.youtube.com/vi/rVpJxWB49fw/mqdefault.jpg)](https://www.youtube.com/watch?v=rVpJxWB49fw)  
▶ [Detecting apriltags — watch on YouTube](https://www.youtube.com/watch?v=rVpJxWB49fw)

### Lane Following
To lane follow, the Duckiebot would determine the center of the lane using its camera. Then it would use a PID controller to adjust itself - turn left if it is to the right of the center, and so on.

More concretely, we'd make two new nodes:
- `lane_detection`, which detects how far from the center of the lane the Duckiebot currently is using the camera. It would publish this error to a topic like `lane_error`.
- `lane_controller`, which subscribes to the `lane_error` topic. The lane error is fed into the PID controller, which then tells the wheels (via `/car_cmd_switch_node/cmd`) how to turn.

To detect the lane error, `lane_detection` would subscribe to the `/camera_node/image/compressed` topic, which is where the Duckiebot's camera publishes its images. It extracts the error from these images.

We created two ways to extract the error - a complex method and a simple method.

#### Complex Method
Our first attempt at lane following was complex. The general steps were as follows:

Get the image from the camera topic, undistort it, and project it to the ground plane.
The below image is the same one from the setup section above where I demonstrated calibrating the camera.

![02 projected](resources/2025-03-11%2002%20projected.png)

To calculate the matrix for this projection, we identified points in the original undistorted image on the grid. Specifically, we looked at the top left point on the grid, then the 3 other points/corners that define a 6x6 tile square. Then we defined where we wanted these points to be projected to. The points we defined were:
```python
src_pts = [[284, 285], [443, 285], [273, 380], [584, 380]]
dst_pts = [[0, 0], [186, 0], [0, 186], [186, 186]]
```
Each of the squares in the grid is 31mm x 31mm, so a 6x6 tile grid would be 186mm x 186mm.

To find the matrix that projects the source points to the destination points, we used
```python
to_ground, _ = cv2.findHomography(src_pts, dst_pts)
```

By doing this projection, each pixel is 1mm x 1mm. We can also calculate easily where in relation to the Duckiebot everything is. This is useful with the common "stopping n cms before a colored line task". With the projection matrix, we can project a single point from camera coordinate to ground plane coordinates.

After the projection, we:
- Find all the yellow pixels with color detection (within a certain distance of the Duckiebot)
- Create a best-fit yellow line
- Find all the white pixels to the left or right of the detected yellow line (if the Duckiebot wants to follow the left or right lane)
- Create a best-fit white line
After this process, the image looks like this:

![Best fit lines](resources/2025-04-26%20best%20fit%20lines.png)

We can also use best-fit lines of degree 2 or more.
![Best fit lines 2](resources/2025-04-26%20best%20fit%20lines%202.png)

Before finding the best-fit line (with `np.polyfit(x, y, degree)`), the image is rotated 90 degrees - vertical lines are difficult with this method.

With the two best-fit lines, we:
- Take their average to get the lane's middle line
- Project the camera's middle line onto the ground plane
- Calculate the error between the camera's mid-line and the lane's mid-line

![Lane error 1](resources/2025-04-26%20lane%20error%201.png)
![Lane error 2](resources/2025-04-26%20lane%20error%202.png)

The lane error looks at the area close to the bot, so that large errors in the distance don't interfere.

We can re-project the image back for display purposes.

![Lane following 1](resources/2025-04-26%20lane%20following%201.png)
![Lane following 2](resources/2025-04-26%20lane%20following%202.png)

We also experimented with an alternate error. We found the following was more stable when the bot lost sight of the yellow or white line.

![Alt error 1](resources/2025-04-27%20alt%20error%201.png)
![Alt error 2](resources/2025-04-27%20alt%20error%202.png)

We found that this method was too computationally heavy for the Duckiebot. It completed a frame once every ~1.5s. Not fast enough for the bot to stay in the lane. To fix this, we quickly created a more simple method.

#### Simple Method
For our simple lane following method, we do the following:
- Undistort the camera image
- Crop off the top part of the image. We do this to save processing time in future CV operations, and because we only care about the bottom of the image.
- Crop off the left or right half of the image. We only look at the white line in this method, which is either to the right or left of the Duckiebot.
- Perform color detection on white - get a bounding box for the white line
- Get the center of the bounding box
- The error given to the PID controller is the distance from the center of this bounding box from a set distance from the edge of the camera image.
In this method, the bot is trying to keep the white line ~10cm to its side, turning towards the line if the bot is too far, and turning away from it if the bot is too close.

Once we implemented our simple lane following method, we were able to perform lane following. Here is a video of our Duckiebot lane following, and a screen recording of its camera output annotated with the error and target.

[![Lane following](https://img.youtube.com/vi/64hXcgZ4Pi8/mqdefault.jpg)](https://www.youtube.com/watch?v=64hXcgZ4Pi8)  
▶ [Lane following — watch on YouTube](https://www.youtube.com/watch?v=64hXcgZ4Pi8)

[![Annotated camera view while lane following](https://img.youtube.com/vi/1pb99h7o2wU/mqdefault.jpg)](https://www.youtube.com/watch?v=1pb99h7o2wU)  
▶ [Annotated camera view while lane following — watch on YouTube](https://www.youtube.com/watch?v=1pb99h7o2wU)

I also recorded a ROS bag of the odometry data during lane following. Here is the graph:

![02 PD Lap](resources/2025-03-11%2002%20PD%20Lap.png)

Combining all the previous ideas, we perform the tag loop. Again, we show the Duckiebot and its annotated camera view.

In the tag loop, we use:
- Lane following to follow the lanes
- Color detection to stop at the red and white lines
- Odometry to know how far to turn at the corners
- Apriltag detection to know what color to set the LEDs

[![The tag loop](https://img.youtube.com/vi/ov9lZxb_gKI/mqdefault.jpg)](https://www.youtube.com/watch?v=ov9lZxb_gKI)  
▶ [The tag loop — watch on YouTube](https://www.youtube.com/watch?v=ov9lZxb_gKI)

[![Annotated camera view during the tag loop](https://img.youtube.com/vi/2jjFZGPb8xg/mqdefault.jpg)](https://www.youtube.com/watch?v=2jjFZGPb8xg)  
▶ [Annotated camera view during the tag loop — watch on YouTube](https://www.youtube.com/watch?v=2jjFZGPb8xg)

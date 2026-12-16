/**
* Name: Gazebo in the loop
* Author: Baptiste Lesquoy
* Description: The full loop. GAMA picks a waypoint and sends a velocity command, Gazebo executes it
*              with real wheels, real friction and real inertia, GAMA reads back the odometry, draws
*              where the robot actually is, and decides the next command from that -- not from what it
*              had asked for.
*
*              The difference with model 05 is the whole point. There, GAMA was the authority and
*              Gazebo drew what it was told. Here Gazebo is the authority: the robot accelerates more
*              slowly than commanded, slides in turns, and stops dead against a wall GAMA does not know
*              about. The "commanded vs measured" chart is where that shows, and the dead-reckoning
*              trace shows how far a model that trusted its own commands would have drifted.
*
*              SETUP -- three terminals, see includes/README.md for the details:
*                  gz sim -r ../includes/gama_loop.sdf
*                  ros2 run ros_gz_bridge parameter_bridge --ros-args \
*                      -p config_file:=../includes/gama_loop_bridge.yaml
*                  (then run this experiment)
*
*              Without Gazebo running the model does not crash: it waits, says so, and nothing moves,
*              because there is no odometry to move on.
* Tags: ros, ros2, gazebo, network, display
*/
model gazebo_in_the_loop

global {

	float step <- 0.05 #s;

	// The arena of gama_loop.sdf: walls at +/- 6, so 12 by 12 centred on the origin
	float arena <- 12.0;
	geometry shape <- square(arena);

	// Gazebo puts the origin at the centre of the arena, GAMA at a corner. Gazebo, like all of ROS, is also
	// right-handed with y pointing north and yaws counter-clockwise, while GAMA's y points down the screen
	// and its headings turn clockwise: the two frames differ by a translation AND a reflection. The
	// ros_location, ros_heading and ros_twist operators do both, as long as they know where the GAMA world
	// sits in ROS. Its centre at the origin is the default, which is exactly this arena, so the line below
	// only says it out loud.
	string frame <- ros_world_frame("world", {0.0, 0.0});

	// A Gazebo position, as you would type it into `gz topic` or read it in the 3D view, as a GAMA one
	point from_gz (float x, float y) {
		return ros_location(["x"::x, "y"::y]);
	}

	ros_node bridge <- ros_node("gama_loop");

	// Reliable, like every ROS command topic: a command that is dropped is a command the robot never
	// hears, and unlike a sensor reading it will not be superseded a moment later.
	ros_topic cmd_topic <- ros_topic("/model/gama_bot/cmd_vel", "geometry_msgs/msg/Twist", "reliable");
	ros_topic odom_topic <- ros_topic("/model/gama_bot/odometry", "nav_msgs/msg/Odometry");
	ros_topic pose_topic <- ros_topic("/model/gama_bot/pose", "geometry_msgs/msg/Pose");

	ros_publisher commands <- ros_publisher(bridge, cmd_topic);

	// Using queues of size 1 because we are only interested in the latest value
	ros_subscription feedback_odom <- ros_subscription(bridge, odom_topic, 1);
	ros_subscription feedback_pose <- ros_subscription(bridge, pose_topic, 1);

	// --- what GAMA asks for -------------------------------------------------------------------------
	float cmd_speed <- 0.0;      // m/s
	float cmd_turn <- 0.0;       // degrees/s

	// --- what Gazebo reports ------------------------------------------------------------------------
	bool connected <- false;
	point measured_position <- world.location;  // converted to GAMA's frame as it is read
	float measured_yaw <- 0.0;             // degrees in [0, 360), in GAMA's frame: clockwise on screen
	float measured_speed <- 0.0;           // m/s, as the wheels actually turned
	list<point> travelled <- [];	

	// --- what GAMA would have believed if it had trusted its own commands ---------------------------
	point dead_reckoned <- world.location;
	float dead_reckoned_yaw <- 0.0;

	// Written in Gazebo coordinates, so the numbers stay the ones you would type into `gz topic` or
	// read in the 3D view, and converted once
	point target;

	init {
		target <- from_gz(3.5, -3.5);

		// Say plainly whether the other side is there. Without this a wrong topic name, a bridge that
		// is not running and a mismatched ROS_DOMAIN_ID all look the same: a robot that never moves.
		connected <- ros_wait_for_publisher(feedback_odom, 5000);
		connected <- connected and ros_wait_for_publisher(feedback_pose, 3000);
		write connected
			? "Odometry and robot pose have been received. Gazebo is in the loop"
			: "no publisher on /model/gama_bot/odometry or /model/gama_bot/pose.\n"
				+ "  Is 'gz sim -r gama_loop.sdf' running, unpaused?\n"
				+ "  Is ros_gz_bridge running with gama_loop_bridge.yaml?\n"
				+ "  Does ROS_DOMAIN_ID match on both sides?";
	}

	// 1. PERCEIVE -- read the truth Gazebo produced
	reflex perceive {
		map<string, unknown> odom <- ros_read_latest(feedback_odom);
		map<string, unknown> pose <- ros_read_latest(feedback_pose);
		if odom != nil and pose != nil {
			connected <- true;

			// geometry_msgs/Pose is the pose in the world frame, whereas odometry starts from wherever the
			// robot was spawned and drifts with wheel slip: so the position comes from the pose...
			measured_position <- ros_location(pose);
			measured_yaw <- ros_heading(pose);
			// ...and the speed from the odometry: twist.twist.linear.x is the speed the wheels actually
			// produced, not the one commanded
			measured_speed <- ros_speed(odom);

			travelled << measured_position;
		}
		
	}

	// 2. DECIDE -- from the measured pose, never from the commanded one
	reflex decide when: connected {
		float bearing <- atan2(target.y - measured_position.y, target.x - measured_position.x);
		// wrapped into [-180, 180] so that turning left by 10 does not read as turning right by 350
		float turn_error <- float(int((bearing - measured_yaw) + 540) mod 360 - 180);
		float distance <- measured_position distance_to target;

		if distance < 0.4 {
			// Arrived, according to Gazebo. Somewhere else to go, kept clear of the walls and the pillar.
			target <- any_location_in(world.shape);
//			one_of(([{3.5, 3.5}, {-3.5, 3.5}, {-3.5, -3.5}, {3.5, -3.5}, {0.0, 4.0}]
//				collect world.from_gz(each.x, each.y)) where (each distance_to target > 1.0));
		}

		// A plain proportional controller: slow down when close, and when badly aimed turn on the spot
		// rather than drive off in the wrong direction
		cmd_speed <- min([0.9, distance * 0.6]) * (abs(turn_error) < 40 ? 1.0 : 0.15);
		cmd_turn <- max([-70.0, min([70.0, turn_error * 1.5])]);
	}

	// 3. ACT -- send it, and integrate the same command separately to see what trusting it would cost
	reflex act when: connected {
		// GAMA turns in degrees per second, ROS in radians per second, and in the opposite direction: a
		// positive turn is clockwise on GAMA's screen, counter-clockwise for ROS. ros_twist does both.
		bool sent <- ros_publish(commands, ros_twist(cmd_speed, cmd_turn));

		dead_reckoned_yaw <- dead_reckoned_yaw + cmd_turn * step;
		dead_reckoned <- dead_reckoned
			+ {cos(dead_reckoned_yaw) * cmd_speed * step, sin(dead_reckoned_yaw) * cmd_speed * step};
	}
}

experiment closed_loop mode: gui {

	// Gazebo runs at a real time factor of 1, so GAMA is held to real time too: 20 commands a second,
	// which is a sane rate for a cmd_vel topic. Without it GAMA would spin as fast as it can and flood
	// the robot with commands computed from odometry it has not had time to receive. This belongs to
	// the experiment, not to global.
	float minimum_cycle_duration <- 0.05 #s;

	// Same trap as in model 05, and worse here because the robot has momentum: cmd_vel is a setpoint
	// that DiffDrive keeps applying, so stopping GAMA leaves the robot driving into a wall. Real bases
	// run a watchdog that zeroes the wheels after a fraction of a second without a command. Once the
	// experiment is closed this button is gone with the node, and the stop has to come from a terminal:
	//     ros2 topic pub --once /model/gama_bot/cmd_vel geometry_msgs/msg/Twist "{}"
	user_command "Stop the robot in Gazebo" {
		cmd_speed <- 0.0;
		cmd_turn <- 0.0;
		bool stopped <- ros_publish(commands, ros_twist(0.0, 0.0));
	}

	output {
		display "Where Gazebo says the robot is" renderer: 2d {
			graphics "arena" {
				draw world.shape color: #white border: #lightgray;
				// the pillar of the SDF world, at (2, 2) in Gazebo's frame
				draw circle(0.6) at: world.from_gz(2.0, 2.0) color: #chocolate;

				draw circle(0.4) at: world.target color: #tomato;
				draw "target" at: world.target + {0.5, 0} color: #tomato font: font("Helvetica", 10);

				// The path actually travelled, as reported on /odom
				list<point> travelled_cpy <- copy(travelled);
				if length(travelled_cpy) > 1 {
					draw line(travelled_cpy) color: #steelblue width: 2;
				}

				// The real robot, and next to it where dead reckoning thought it would be
				draw triangle(0.6) at: world.measured_position rotate: world.measured_yaw + 90
					color: #steelblue;
				draw triangle(0.6) at: world.dead_reckoned rotate: world.dead_reckoned_yaw + 90
					color: rgb(180, 180, 180, 120);
			}
		}

		display "What GAMA asked vs what Gazebo did" renderer: 2d {
			chart "Forward speed (m/s)" kind: series {
				data "commanded" value: world.cmd_speed color: #tomato;
				data "measured on /odom" value: world.measured_speed color: #steelblue;
			}
		}

		display "Cost of trusting your own commands" renderer: 2d {
			chart "Dead reckoning error (m)" kind: series {
				data "drift" value: world.dead_reckoned distance_to world.measured_position color: #purple;
			}
		}

		monitor "connected to Gazebo" value: world.connected;
		monitor "odometry messages received" value: ros_received(world.feedback_odom);
		monitor "odometry skipped (expected, queue of 1)" value: ros_dropped(world.feedback_odom);
		monitor "distance to target (m)" value: world.measured_position distance_to world.target;
	}
}

/**
* Name: AlphaBot2 - controller in GAMA
* Author: Baptiste Lesquoy
* Description: The whole control loop in the model: GAMA reads where the robot is, decides a speed and a
*              rate of turn, turns them into a duty cycle per wheel, and sends [left, right] to the robot.
*
*              Halfway between the two other ways of driving an AlphaBot2:
*              - model 10: the ros_moving skill sends cmd_vel, alphabot2_bridge.py does the kinematics on
*                the Pi, and the pose is estimated (dead reckoning);
*              - the Tango middleware alone: GAMA only asks for a speed and a heading on /tango/requests,
*                and the middleware runs the controller (see tango-middleware/docs/gama/tango_demo.gaml).
*              Here the Pi only applies duty cycles (alphabot2_wheels.py), the middleware only films (the
*              pose of the robot, measured with its tag), and everything in between is the GAML below, to
*              read, change and experiment with.
*
*              The wheel model is the one the middleware uses for a 'wheels' output, with the same
*              parameters: run its 'full' calibration once, copy the values of the robot's calibration
*              (Robots tab, or robots[].calibration in config.yaml) into the parameters of this experiment.
*
*              SETUP:
*                  on the Pi:          python3 alphabot2_wheels.py --ros-args -r __ns:=/alphabot2
*                  in the middleware:  a robot named alphabot2, output 'wheels' on /{name}/wheels, calibrated
*                                      ('full'), then UNTICK 'enabled': the middleware keeps tracking it and
*                                      publishing its pose, but stops sending it commands, which would fight
*                                      with the ones of this model on the same topic.
*                  here:               the physical bounds of the field below, as given by the positions of
*                                      the boundary tags in the middleware (World & GAMA tab), then run.
* Tags: ros, ros2, alphabot2, robot, tango, control
*/
model alphabot2_controller_in_gama

global {

	float step <- 0.05 #s;

	// ------------------------------------------------------------------ the field, in the middleware's frame
	// Metres, x to the right and y UP, as the boundary tags define it. GAMA's y points down: the conversion is
	// in to_gama, nowhere else.
	point field_min <- {0.0, 0.0};
	point field_max <- {1.2, 1.2};
	geometry shape <- rectangle(field_max.x - field_min.x, field_max.y - field_min.y) at_location
		{(field_max.x - field_min.x) / 2, (field_max.y - field_min.y) / 2};

	// ------------------------------------------------------------------ ROS
	string robot_name <- "alphabot2";
	string tango_ns <- "/tango";
	ros_node node <- ros_node("gama_alphabot2_controller");
	// Every robot the middleware tracks, physical and GAMA-frame poses, as JSON, at its publish_rate
	ros_topic state_topic <- ros_topic(tango_ns + "/robots/state", "std_msgs/msg/String");
	// What alphabot2_wheels.py listens to: [left, right], signed duty cycles in [-1, 1]
	ros_topic wheels_topic <- ros_topic("/" + robot_name + "/wheels", "std_msgs/msg/Float64MultiArray");
	ros_subscription states <- ros_subscription(node, state_topic, 1);
	ros_publisher wheels <- ros_publisher(node, wheels_topic);

	// ------------------------------------------------------------------ controller
	float cruise_speed <- 0.12;     // m/s
	float k_heading <- 2.5;         // rad/s of turn per rad of heading error
	float k_distance <- 1.5;        // 1/s: slows down when the waypoint is close
	float arrival <- 0.04;          // m
	float pose_timeout <- 0.5;      // s without a fresh pose of a visible tag: stop

	// ------------------------------------------------------------------ wheel model (middleware calibration)
	// Placeholders until you copy yours: they match a 30 % dead zone and 1 m/s at full power
	float wheel_gain <- 0.7;            // raw command (duty, 0..1) per m/s of a wheel
	float wheel_deadband <- 0.3;        // smallest raw command that moves the robot straight
	float wheel_turn_deadband <- -1.0;  // smallest one that turns it in place; negative = wheel_deadband
	float wheel_base <- 0.1;            // m, effective
	float right_wheel_scale <- 1.0;     // factor on the right command (imbalance)
	float drift_per_meter <- 0.0;       // rad/m of curve when driving straight, compensated
	bool invert_left <- false;
	bool invert_right <- false;
	float max_linear <- 0.5;            // m/s
	float max_angular <- 3.0;           // rad/s
	float max_raw <- 1.0;

	// A square around the centre of the field, in the middleware's frame
	float side <- 0.5;
	list<point> waypoints <- [
		{-side / 2, -side / 2}, {side / 2, -side / 2}, {side / 2, side / 2}, {-side / 2, side / 2}
	] collect (each + (field_min + field_max) / 2);

	init {
		create alphabot { name <- robot_name; }
		if !ros_wait_for_subscriber(wheels, 3000) {
			write "Nobody listens on /" + robot_name + "/wheels: is alphabot2_wheels.py running, in that namespace?";
		}
	}

	// Middleware frame (m, y up) -> GAMA's (m, y down, origin at the top left of the field)
	point to_gama(point p) {
		return {p.x - field_min.x, field_max.y - p.y};
	}
}

species alphabot {

	// measured, middleware frame: metres, radians counter-clockwise
	float x;
	float y;
	float theta;
	bool visible <- false;
	float last_pose <- -1.0;      // machine time (ms) of the last pose of a visible tag

	int next <- 0;
	bool driving <- true;
	float v_sent <- 0.0;          // m/s, last body command
	float w_sent <- 0.0;          // rad/s, last body command
	list<float> duty <- [0.0, 0.0];
	list<point> travelled;

	// ------------------------------------------------------------------ perception
	reflex perceive {
		map<string, unknown> msg <- ros_read_latest(states);
		if msg = nil { return; }
		map<string, unknown> robots_state <- map<string, unknown>(map<string, unknown>(from_json(string(msg["data"])))["robots"]);
		if !(robots_state contains_key name) { return; }
		map<string, unknown> s <- map<string, unknown>(robots_state[name]);
		visible <- bool(s["visible"]);
		if visible {
			x <- float(s["x"]);
			y <- float(s["y"]);
			theta <- float(s["theta"]);   // already corrected by the calibrated heading_offset of the tag
			last_pose <- gama.machine_time;
			location <- world.to_gama({x, y});
			travelled << location;
		}
	}

	// ------------------------------------------------------------------ decision: speed and rate of turn
	reflex decide {
		bool fresh <- last_pose >= 0 and (gama.machine_time - last_pose) < pose_timeout * 1000;
		if !driving or !fresh {
			do send(v: 0.0, w: 0.0);
			return;
		}
		point target <- world.waypoints[next];
		float distance <- {x, y} distance_to target;
		if distance < arrival {
			next <- (next + 1) mod length(world.waypoints);
			target <- world.waypoints[next];
			distance <- {x, y} distance_to target;
		}
		// GAML angles are degrees. In the middleware's frame y points up, so atan2 is counter-clockwise, like theta.
		float error <- wrap180(atan2(target.y - y, target.x - x) - theta * 180 / #pi);
		// Forward only when roughly facing the target, slower when close to it
		float v <- min([cruise_speed, k_distance * distance]) * max([0.0, cos(error)]);
		float w <- k_heading * error * #pi / 180;
		do send(v: v, w: w);
	}

	// ------------------------------------------------------------------ action: body command -> wheel duty cycles
	// The middleware's RobotModel.to_raw for a 'wheels' output, line for line
	action send(float v, float w) {
		v <- max([-max_linear, min([max_linear, v])]);
		w <- w - drift_per_meter * v;
		w <- max([-max_angular, min([max_angular, w])]);
		float spin <- abs(w) * wheel_base / 2;
		float vl <- v - w * wheel_base / 2;
		float vr <- v + w * wheel_base / 2;
		// turning in place needs more torque than driving straight: blend the two dead zones
		float dead <- wheel_deadband;
		if wheel_turn_deadband >= 0 and abs(v) + spin > 1e-9 {
			dead <- wheel_deadband + (wheel_turn_deadband - wheel_deadband) * spin / (abs(v) + spin);
		}
		float left <- raw(vl, wheel_gain, dead);
		float right <- raw(vr, wheel_gain * right_wheel_scale, dead);
		duty <- [invert_left ? -left : left, invert_right ? -right : right];
		v_sent <- v;
		w_sent <- w;
		bool sent <- ros_publish(wheels, ["data"::duty]);
	}

	float raw(float speed, float gain, float dead) {
		if abs(speed) < 1e-9 { return 0.0; }
		float r <- dead + gain * abs(speed);
		return (speed < 0 ? -1 : 1) * min([max_raw, r]);
	}

	float wrap180(float a) {
		float r <- a;
		loop while: r > 180.0 { r <- r - 360.0; }
		loop while: r <= -180.0 { r <- r + 360.0; }
		return r;
	}

	aspect default {
		if length(travelled) > 1 { draw line(copy(travelled)) color: #lightsteelblue; }
		// GAMA headings turn clockwise on screen: the opposite of theta
		draw triangle(0.08) rotate: -theta * 180 / #pi + 90 color: visible ? #steelblue : #lightgray;
	}
}

experiment drive type: gui {

	// A real robot runs in real time
	float minimum_cycle_duration <- 0.05 #s;

	parameter "Cruise speed (m/s)" var: cruise_speed min: 0.0 max: 0.5 category: "Controller";
	parameter "Heading gain (1/s)" var: k_heading min: 0.0 max: 10.0 category: "Controller";
	parameter "Distance gain (1/s)" var: k_distance min: 0.0 max: 10.0 category: "Controller";

	parameter "wheel_gain" var: wheel_gain category: "Calibration (from the middleware)";
	parameter "wheel_deadband" var: wheel_deadband category: "Calibration (from the middleware)";
	parameter "wheel_turn_deadband (<0 = none)" var: wheel_turn_deadband category: "Calibration (from the middleware)";
	parameter "wheel_base (m)" var: wheel_base category: "Calibration (from the middleware)";
	parameter "right_wheel_scale" var: right_wheel_scale category: "Calibration (from the middleware)";
	parameter "drift_per_meter" var: drift_per_meter category: "Calibration (from the middleware)";
	parameter "invert_left" var: invert_left category: "Calibration (from the middleware)";
	parameter "invert_right" var: invert_right category: "Calibration (from the middleware)";

	parameter "Field min (m)" var: field_min category: "Field";
	parameter "Field max (m)" var: field_max category: "Field";

	user_command "Stop" {
		ask alphabot { driving <- false; do send(v: 0.0, w: 0.0); }
	}

	user_command "Resume" {
		ask alphabot { driving <- true; }
	}

	output {
		display "Field (measured by the camera)" type: 2d {
			graphics "field" {
				draw world.shape color: #white border: #lightgray;
				draw polygon(world.waypoints collect world.to_gama(each)) wireframe: true color: #tomato;
			}
			species alphabot aspect: default;
		}

		display "Commands" type: 2d refresh: every(2 #cycle) {
			chart "Duty cycles sent" type: series y_range: [-1.0, 1.0] {
				data "left" value: first(alphabot).duty[0] color: #steelblue marker: false;
				data "right" value: first(alphabot).duty[1] color: #tomato marker: false;
			}
		}

		monitor "robot seen" value: first(alphabot).visible;
		monitor "speed sent (m/s)" value: first(alphabot).v_sent;
		monitor "turn sent (rad/s)" value: first(alphabot).w_sent;
		monitor "duty [left, right]" value: first(alphabot).duty;
		monitor "poses received" value: ros_received(states);
	}
}

/**
* Name: Sharks and fish - Tango robots
* Author: Baptiste Lesquoy
* Description: Model 12 again, but the body of each shark is a real robot. The Tango middleware films it, says
*              where it is, and drives it:
*
*                  GAMA  -- /tango/requests: a speed and a heading -->  middleware  -- wheels -->  robot
*                  GAMA  <-- /tango/robots/state: where it is -------   middleware  <-- camera --  robot
*
*              The fish, the corals, the hunt and the display are imported and left as they are. Only two actions
*              of the shark change:
*                  sense    read the position measured by the middleware, instead of the one of the agent
*                  act      send the decision to the middleware, instead of moving the agent
*              Nothing in GAMA moves the shark any more: it goes where the robot goes.
*
*              With 'GAMA steers the robots' unticked, GAMA sends nothing and only watches: drive the robots
*              from the interface of the middleware, or push them by hand, and the fish still flee.
*
*              Once projected onto the field, each shark surrounds its robot. The middleware must still read the
*              tags under that light, so the model keeps white discs over the robots, and white squares over the
*              tags in the corners: see 'kept_clear'. To fit the display to the field, see model 12; the corners
*              of the world go on the centres of the four tags.
*
*              SETUP:
*                  in the middleware:  the robots named below, calibrated, and a GAMA world of 100 x 100
*                                      (logical.width and logical.height: the default height is 62.5).
*                                      With no robot at hand, its simulated camera and robots do as well:
*                                          python -m tango_mw run --camera synthetic --bus ros2
*                  here:               the ROS domain of the middleware (its ROS_DOMAIN_ID, 42 in its manual)
*                                      and the names of the robots, in the parameters. One robot, one shark.
* Tags: ros, ros2, robot, tango, flocking, predator, prey, import, projection
*/
model sharks_and_fish_tango

import "12 Sharks and fish.gaml"

global {

	// ------------------------------------------------------------------ ROS
	// The plugin does not read the ROS_DOMAIN_ID environment variable: a node joins the domain it is given
	int ros_domain <- 42;
	string ns <- "/tango";
	ros_node node <- ros_node("gama_sharks", ros_domain);
	// Both topics carry JSON, in the units of the GAMA world: the middleware does the conversion
	ros_publisher requests <- ros_publisher(node, ros_topic(ns + "/requests", "std_msgs/msg/String"));
	ros_subscription states <- ros_subscription(node, ros_topic(ns + "/robots/state", "std_msgs/msg/String"), 1);

	// ------------------------------------------------------------------ robots
	list<string> robot_names <- ["robot1"];    // as in the middleware
	bool gama_steers <- true;
	map<string, unknown> robots_state;         // the last thing the middleware said: robot name -> its state

	// ------------------------------------------------------------------ tags
	// Where nothing is drawn, in units of the world: 1 is 1.5 cm on the 1.5 m field of the Tango manual. A robot
	// needs more than its tag and the white margin around it: the image is late on the robot, by some 0.2 s, and
	// falls a little to the side on its back, which is not on the floor
	float clear_around_robots <- 7.0;          // radius
	float clear_around_corners <- 6.0;         // half a side

	init {
		if !ros_wait_for_subscriber(requests, 3000) {
			write "Nobody listens on " + ns + "/requests, on ROS domain " + ros_domain
				+ ": is the middleware running, on that domain and with ROS?";
		}
	}

	action create_sharks() {
		loop robot over: robot_names {
			create robot_shark {
				name <- robot;
			}
		}
	}

	list<geometry> kept_clear() {
		list<geometry> places <- [{0, 0}, {world_size, 0}, {world_size, world_size}, {0, world_size}]
			collect (square(2 * clear_around_corners) at_location each);
		return places + (sharks collect (circle(clear_around_robots) at_location each.location));
	}

	// The world runs before its agents: the sharks sense what has just been read
	reflex read_robots {
		map<string, unknown> msg <- ros_read_latest(states);
		if msg != nil {
			robots_state <- map<string, unknown>(map<string, unknown>(from_json(string(msg["data"])))["robots"]);
		}
	}
}

species robot_shark parent: shark {

	bool visible <- false;    // does the camera see it now?

	action sense() {
		map<string, unknown> state <- map<string, unknown>(robots_state[name]);
		visible <- state != nil and bool(state["visible"]);
		outline <- visible ? #black : #silver;
		if state = nil or !bool(state["ever_seen"]) { return; }

		map<string, unknown> pose <- map<string, unknown>(state["logical"]);
		// Location first: setting it turns the heading of an agent with the moving skill
		location <- {float(pose["x"]), float(pose["y"])};
		heading <- float(pose["heading"]);

		// The fish have nothing to fear from a robot that was never seen: it enters the water now
		if !(sharks contains self) { sharks << self; }
	}

	// Sent at every step: the middleware stops a robot that receives no request for one second, so pausing or
	// closing GAMA stops the robots
	action act() {
		if !gama_steers { return; }
		// GAMA does not drive a robot it cannot see
		if !visible { do stay(); }
		bool sent <- ros_publish(requests, ["data"::to_json(["robot"::name, "speed"::wanted_speed, "heading"::wanted_heading])]);
	}
}

experiment tango_robots parent: ocean type: gui {

	parameter "ROS domain (the middleware's ROS_DOMAIN_ID)" var: ros_domain min: 0 max: 232 category: "Robots";
	parameter "Names of the robots" var: robot_names category: "Robots";
	parameter "GAMA steers the robots" var: gama_steers category: "Robots";
	parameter "Blank around the robots (radius)" var: clear_around_robots min: 0.0 max: 20.0 category: "Display";
	parameter "Blank around the corner tags (half a side)" var: clear_around_corners min: 0.0 max: 20.0 category: "Display";

	output {
		monitor "Middleware listening" value: ros_subscriber_count(requests) > 0;
		monitor "States received" value: ros_received(states);
		monitor "Robots seen by the camera" value: (agents of_generic_species robot_shark) where (robot_shark(each).visible) collect each.name;
	}
}

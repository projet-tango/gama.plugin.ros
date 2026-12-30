/**
* Name: Sharks and fish - gamepad
* Author: Baptiste Lesquoy
* Description: Model 13 again, but the user is the shark: the left stick of a gamepad says where to go, and how
*              fast. Everything still goes through GAMA:
*
*                  gamepad  -->  GAMA  -- ROS -->  middleware  -->  robot  -- camera -->  middleware  -- ROS -->  GAMA
*
*              Only one action of the shark changes, 'decide': the stick instead of the hunt. Sensing and acting
*              are the ones of model 13, so the robot is still kept inside the world, and still stops when the
*              camera loses it or when GAMA is paused.
*
*              Push the stick towards where the shark must go on the screen, not relative to its own front: the
*              middleware does the turning. Gamepads can be plugged in at any time, each one takes the next shark.
*              A shark with no gamepad waits, unless told to hunt on its own as in model 13.
*
*              SETUP:
*                  the gamepad plugin for GAMA, as well as this one: without it, this model does not compile.
*                      https://github.com/gama-platform-plugins/gama.plugin.gamepad
*                  the rest as for model 13.
* Tags: ros, ros2, robot, tango, gamepad, interaction, flocking, predator, prey, import
*/
model sharks_and_fish_gamepad

import "13 Sharks and fish - Tango robots.gaml"

global {

	float dead_zone <- 0.15;                // a stick at rest is never exactly at 0
	// Pushing a stick up gives 1 on Windows and -1 on Linux and macOS
	bool up_is_positive <- true;
	bool hunt_without_gamepad <- false;

	action create_sharks() {
		loop robot over: robot_names {
			create gamepad_shark {
				name <- robot;
			}
		}
	}

	// Gamepads come and go: a shark keeps its own for as long as it is there
	reflex plug_gamepads {
		list<string> connected <- get_gamepads("");
		ask gamepad_shark where (each.gamepad != nil and !(connected contains each.gamepad)) {
			write name + " lost its gamepad";
			gamepad <- nil;
		}
		loop id over: connected - (gamepad_shark collect each.gamepad) {
			gamepad_shark free <- first(gamepad_shark where (each.gamepad = nil));
			if free != nil {
				free.gamepad <- id;
				write free.name + " is steered with " + gamepad_name(id);
			}
		}
	}
}

species gamepad_shark parent: robot_shark {

	string gamepad <- nil;

	action decide() {
		if gamepad != nil {
			do follow_stick();
		} else if hunt_without_gamepad {
			do hunt();
		} else {
			do stay();
		}
	}

	action follow_stick() {
		float x <- stick("X");
		// GAMA's y axis points down the screen
		float y <- up_is_positive ? -stick("Y") : stick("Y");
		float push <- min([1.0, sqrt(x * x + y * y)]);
		if push < dead_zone {
			do stay();
			return;
		}
		wanted_speed <- shark_speed * push;
		wanted_heading <- atan2(y, x);
	}

	// The position of the left stick along one axis, between -1 and 1. Its name depends on the gamepad and on the
	// system: 'write gamepad_components(gamepad);' lists the ones of yours.
	float stick(string axis) {
		list<string> components <- gamepad_components(gamepad);
		string component <- first(["LEFT_THUMB_" + axis, "LEFT_AXIS_" + axis] where (components contains each));
		return component = nil ? 0.0 : gamepad_value(gamepad, component);
	}
}

experiment gamepad parent: tango_robots type: gui {

	parameter "Dead zone of the stick" var: dead_zone min: 0.0 max: 0.9 category: "Gamepad";
	parameter "Up is positive (Windows)" var: up_is_positive category: "Gamepad";
	parameter "Hunt when there is no gamepad" var: hunt_without_gamepad category: "Gamepad";

	output {
		monitor "Gamepads" value: gamepad_shark collect (each.name + ": " + (each.gamepad = nil ? "none" : gamepad_name(each.gamepad)));
	}
}

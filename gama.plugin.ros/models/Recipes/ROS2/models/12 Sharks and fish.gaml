/**
* Name: Sharks and fish
* Author: Baptiste Lesquoy
* Description: Fish school together and swim away from the sharks that come too close. No ROS here: this is
*              the base of two other models, which import it and only change the shark.
*              - 13: the body of a shark is a real robot, tracked and driven by the Tango middleware;
*              - 14: the same, and the user steers that robot with a gamepad.
*
*              The fish follow the three rules of flocking (separation, alignment, cohesion), plus one that
*              makes them flee. They only look at where the sharks are, never at what moves them. When they can,
*              they flee into a coral: a shark does not see the fish in there, and has to swim over the coral to
*              drive them out.
*
*              The display is made to be projected onto the floor, over real robots: it is white, and so are the
*              sharks, which only have an outline. To fit it to the floor, tick 'Show the edges of the world',
*              press K in the display and drag its corners; K again puts the 'keystone' facet to add to the
*              display in the clipboard.
*
*              A shark does three things per step, each in its own action, so that a model importing this one
*              can replace one of them and keep the others:
*                  sense    where am I?                      here: nothing to do, the simulation knows
*                  decide   which way, and how fast?         here: hunt a fish
*                  act      make it happen                   here: move the agent
* Tags: flocking, boids, predator, prey, import, projection
*/
model sharks_and_fish

global {

	float step <- 0.1 #s;

	// 100 x 100, the default GAMA world of the Tango demos. Distances below are in these units, and speeds in
	// units per second.
	float world_size <- 100.0;
	geometry shape <- square(world_size);

	// ------------------------------------------------------------------ fish
	int nb_fish <- 120;
	float fish_speed <- 6.0;          // when calm
	float flee_speed <- 16.0;         // when a shark is close: faster than it
	float sight <- 10.0;              // how far a fish sees the others
	float personal_space <- 3.5;      // closer than that, it moves away from them
	float danger_distance <- 26.0;    // how close the middle of a shark can come before the fish flee

	float separation_weight <- 12.0;
	float alignment_weight <- 1.5;
	float cohesion_weight <- 0.6;
	float flee_weight <- 90.0;
	float wall_weight <- 120.0;
	float fish_border <- 8.0;         // the fish turn back this far from the edges

	// ------------------------------------------------------------------ sharks
	int nb_sharks <- 1;
	float shark_speed <- 8.0;
	float shark_turn_rate <- 120.0;   // degrees per second
	float shark_border <- 10.0;       // the middle of a shark does not go closer to the edges
	float shark_length <- 34.0;       // a fish is about 2.5 long
	float outline_width <- 0.6;       // in units of the world, for the same thickness on any screen or projector

	// The sharks the fish are afraid of, whatever their species: the models importing this one put theirs here
	list<shark> sharks;

	// ------------------------------------------------------------------ corals
	int nb_corals <- 5;
	float coral_radius <- 7.0;
	int coral_capacity <- 12;         // how many fish can hide in the same one
	float shelter_range <- 30.0;      // how far a fish looks for one when it flees
	float shelter_weight <- 80.0;

	// ------------------------------------------------------------------ display
	// Also the colour of the sharks. Keep it light: when projected over robots, it is what lights their tags
	rgb background_color <- #white;
	bool show_edges <- false;         // to fit the projection to the floor

	init {
		do create_corals();
		create fish number: nb_fish;
		do create_sharks();
	}

	// Anywhere away from the edges, but not too close to each other
	action create_corals() {
		geometry free_space <- square(world_size - 2 * (fish_border + coral_radius)) at_location {world_size / 2, world_size / 2};
		loop times: nb_corals {
			if free_space = nil { return; }
			point place <- any_location_in(free_space);
			create coral with: [location::place];    // 'with', for its init to know where it is
			free_space <- free_space - (circle(3 * coral_radius) at_location place);
		}
	}

	// Replaced by the models importing this one, to create their own species of shark
	action create_sharks() {
		create shark number: nb_sharks {
			sharks << self;
		}
	}

	// Where nothing must be drawn, whatever swims there. Replaced by the models importing this one, which have tags
	// to keep readable
	list<geometry> kept_clear() {
		return [];
	}

	// An angle brought back between -180 and 180, so that turning left by 10 does not read as right by 350
	float wrap180(float angle) {
		float a <- angle;
		loop while: a > 180.0 { a <- a - 360.0; }
		loop while: a <= -180.0 { a <- a + 360.0; }
		return a;
	}
}

species coral {

	geometry shape <- circle(coral_radius);
	rgb color <- one_of([#hotpink, #mediumorchid, #mediumseagreen, #goldenrod]);

	list<fish> guests <- [] update: fish where (each.shelter = self);
	// A shark this close drives everybody out
	bool under_attack <- false update: !empty(sharks where (each.location distance_to location < coral_radius + shark_length / 4));

	// Seen from above: branches that leave the centre, and fork
	list<geometry> branches;

	init {
		int nb_branches <- rnd(6, 8);
		loop i from: 0 to: nb_branches - 1 {
			float direction <- i * 360 / nb_branches + rnd(-12.0, 12.0);
			point fork <- location + {cos(direction), sin(direction)} * coral_radius * rnd(0.45, 0.6);
			branches << line([location, fork]) + 0.55;
			loop side over: [-1, 1] {
				float turned <- direction + side * rnd(18.0, 32.0);
				branches << line([fork, fork + {cos(turned), sin(turned)} * coral_radius * rnd(0.3, 0.45)]) + 0.4;
			}
		}
	}

	aspect default {
		// drawn over the fish, which are still seen through it
		draw shape color: rgb(color, 60);
		loop branch over: branches {
			draw branch color: rgb(color, 200);
		}
	}
}

species fish {

	point velocity <- {rnd(-1.0, 1.0), rnd(-1.0, 1.0)} * fish_speed;
	bool scared <- false;
	coral shelter <- nil;             // the coral it wants to hide in
	bool hidden <- false;             // is it in there?
	float calm_at <- 0.0;             // simulated time (s) at which it dares to come out
	float size <- rnd(0.8, 1.2);
	rgb color <- hsb(rnd(0.5, 0.7), 0.9, rnd(0.4, 0.8));    // dark enough to be seen on white

	reflex swim {
		list<shark> threats <- sharks where (each.location distance_to location < danger_distance);
		scared <- !empty(threats);
		do look_for_shelter(threats);

		// The sum of what each rule asks for, as an acceleration
		point steering <- {rnd(-4.0, 4.0), rnd(-4.0, 4.0)};

		// separation: not too close to the others
		list<fish> neighbours <- fish at_distance sight;
		loop other over: neighbours where (each distance_to self < personal_space) {
			steering <- steering + away_from(other.location, personal_space) * separation_weight;
		}

		// In a coral that is all, the fish waits. The rest is for open water
		if !hidden {
			list<fish> school <- neighbours where (!each.hidden);
			if !empty(school) {
				// alignment: swim the same way as the others
				steering <- steering + (mean(school collect each.velocity) - velocity) * alignment_weight;
				// cohesion: stay with them
				steering <- steering + (mean(school collect each.location) - location) * cohesion_weight;
			}

			// flight: the closer the shark, the stronger, and towards a coral if there is one
			loop threat over: threats {
				steering <- steering + away_from(threat.location, danger_distance) * flee_weight;
			}
			if shelter != nil {
				steering <- steering + (shelter.location - location) / (shelter.location distance_to location) * shelter_weight;
			}

			// the edges of the world push back, more and more
			steering <- steering + {
				max([0.0, fish_border - location.x]) - max([0.0, location.x - (world_size - fish_border)]),
				max([0.0, fish_border - location.y]) - max([0.0, location.y - (world_size - fish_border)])
			} / fish_border * wall_weight;
		}

		// never still, and never faster than it can swim: a fish that is no longer scared slows down little by little,
		// and one that enters a coral brakes hard
		float slowest <- hidden ? 0.3 : fish_speed / 2;
		float fastest <- hidden ? max([1.0, norm(velocity) * 0.7]) : (scared ? flee_speed : max([fish_speed, norm(velocity) * 0.95]));
		velocity <- velocity + steering * step;
		float speed <- norm(velocity);
		velocity <- speed > 0 ? velocity / speed * max([slowest, min([fastest, speed])]) : {slowest, 0.0};

		point next <- location + velocity * step;
		location <- {max([0.0, min([world_size, next.x])]), max([0.0, min([world_size, next.y])])};
	}

	// A fish keeps its coral until the danger has been over for a while, or until a shark comes to drive it out
	action look_for_shelter(list<shark> threats) {
		if !empty(threats) {
			calm_at <- time + rnd(3.0, 10.0);
		}
		if shelter != nil and (time > calm_at or shelter.under_attack) {
			shelter <- nil;
		}
		if !empty(threats) and shelter = nil {
			// the closest one with room left, unless a shark is closer to it than the fish
			loop refuge over: (coral where (!each.under_attack and length(each.guests) < coral_capacity
					and each.location distance_to location < shelter_range)) sort_by (each.location distance_to location) {
				float way <- refuge.location distance_to location;
				if threats all_match (each.location distance_to refuge.location > way) {
					shelter <- refuge;
					refuge.guests << self;
					break;
				}
			}
		}
		hidden <- shelter != nil and shelter.location distance_to location < coral_radius;
	}

	// A push directed away from a point: 1 when on it, 0 at the given range
	point away_from(point danger, float range) {
		float d <- location distance_to danger;
		if d >= range { return {0.0, 0.0}; }
		if d < 0.01 { return {rnd(-1.0, 1.0), rnd(-1.0, 1.0)}; }
		return (location - danger) / d * (1 - d / range);
	}

	aspect default {
		// drawn with the head to the right, which is heading 0
		draw polygon([{1.2, 0}, {0.5, 0.45}, {-0.6, 0.12}, {-1.3, 0.5}, {-1.3, -0.5}, {-0.6, -0.12}, {0.5, -0.45}])
			scaled_by size at: location rotate: atan2(velocity.y, velocity.x) color: scared and !hidden ? #orangered : color;
	}
}

species shark skills: [moving] {

	// What 'decide' wants and 'act' carries out
	float wanted_speed <- 0.0;        // units per second
	float wanted_heading <- 0.0;      // degrees, GAMA's convention: 0 to the right, clockwise on screen

	fish prey;
	float bored_at <- 0.0;            // simulated time (s) at which it gives up on this prey

	rgb outline <- #black;

	reflex swim {
		do sense();
		do decide();
		do stay_inside();
		do act();
	}

	action sense() {
		// location and heading are the ones of the agent: nothing to read
	}

	action decide() {
		do hunt();
	}

	action act() {
		// a shark turns, it does not spin on the spot
		float most <- shark_turn_rate * step;
		heading <- heading + max([-most, min([most, world.wrap180(wanted_heading - heading)])]);
		do move(speed: wanted_speed, heading: heading);
	}

	// Swim after a fish. They are faster than it: after a few seconds, or when the fish hides, it tries its luck
	// with another one, which also takes it out of the corners
	action hunt() {
		if prey = nil or prey.hidden or time > bored_at {
			prey <- one_of(fish where (!each.hidden));
			bored_at <- time + rnd(4.0, 10.0);
		}
		if prey = nil {
			do stay();
			return;
		}
		wanted_speed <- shark_speed;
		wanted_heading <- atan2(prey.location.y - location.y, prey.location.x - location.x);
	}

	action stay() {
		wanted_speed <- 0.0;
		wanted_heading <- heading;
	}

	// Whatever was decided, do not swim out of the world: near an edge, slide along it while coming back, or stop if
	// the edge is straight ahead. A shark that is not moving is left alone.
	action stay_inside() {
		if wanted_speed <= 0.0 { return; }
		float vx <- wanted_speed * cos(wanted_heading);
		float vy <- wanted_speed * sin(wanted_heading);
		float far_border <- world_size - shark_border;
		if location.x < shark_border { vx <- max([vx, shark_border - location.x]); }
		if location.x > far_border { vx <- min([vx, far_border - location.x]); }
		if location.y < shark_border { vy <- max([vy, shark_border - location.y]); }
		if location.y > far_border { vy <- min([vy, far_border - location.y]); }
		if vx * cos(wanted_heading) + vy * sin(wanted_heading) <= 0.0 {
			do stay();
			prey <- nil;    // out of reach: hunt another one
			return;
		}
		wanted_speed <- min([shark_speed, sqrt(vx * vx + vy * vy)]);
		wanted_heading <- atan2(vy, vx);
	}

	// A point of the body, given with the shark heading right and 10 long: where it is in the world. The point {0, 0}
	// is the location of the shark
	point on_body(point p) {
		float scale <- shark_length / 10;
		return location + {p.x * cos(heading) - p.y * sin(heading), p.x * sin(heading) + p.y * cos(heading), p.z} * scale;
	}

	// Of the colour of the background, to hide what swims under it and leave the back of a robot blank
	aspect default {
		// one side, from the nose to the tail
		list<point> side <- [{5, 0}, {4.75, 0.35}, {4.1, 0.95}, {3.2, 1.55}, {2.1, 2.0}, {1.1, 2.2}, {0.2, 3.3}, {-1.0, 4.4}, {-0.9, 3.2},
			{-0.5, 2.15}, {-1.4, 1.8}, {-2.4, 1.2}, {-3.0, 1.5}, {-3.0, 0.8}, {-3.9, 0.3}, {-4.4, 1.1}, {-5.3, 2.1}, {-4.9, 0.8}, {-4.65, 0}];
		geometry body <- polygon((side + reverse(side collect ({each.x, -each.y}))) collect on_body(each));
		draw body color: background_color;
		// Around the body rather than under it, and the details a little above it: on a 3d display, what is drawn
		// last does not always hide the rest
		draw (body + outline_width) - body color: outline;
		loop s over: [-1, 1] {
			draw circle(shark_length / 70) at: on_body({3.9, s * 0.7, 0.03}) color: outline;
			// gills
			loop x over: [2.7, 3.0, 3.3] {
				draw line([on_body({x, s * 1.35}), on_body({x + 0.15, s * 0.8})]) + outline_width / 4
					at: on_body({x + 0.075, s * 1.075, 0.03}) color: outline;
			}
		}
	}
}

// What the experiments of the three models have in common
experiment ocean virtual: true {

	// Real time: a second of simulation lasts a second, which robots and players need
	float minimum_cycle_duration <- 0.1 #s;

	parameter "Number of fish" var: nb_fish min: 0 max: 500 category: "Fish";
	parameter "Speed when calm" var: fish_speed min: 1.0 max: 20.0 category: "Fish";
	parameter "Speed when fleeing" var: flee_speed min: 1.0 max: 40.0 category: "Fish";
	parameter "Flee a shark closer than" var: danger_distance min: 0.0 max: 50.0 category: "Fish";
	parameter "Separation" var: separation_weight min: 0.0 max: 50.0 category: "Flocking";
	parameter "Alignment" var: alignment_weight min: 0.0 max: 10.0 category: "Flocking";
	parameter "Cohesion" var: cohesion_weight min: 0.0 max: 5.0 category: "Flocking";
	parameter "Speed" var: shark_speed min: 0.0 max: 30.0 category: "Sharks";
	parameter "Length" var: shark_length min: 5.0 max: 60.0 category: "Sharks";
	parameter "Show the edges of the world" var: show_edges category: "Display";
	parameter "Number of corals" var: nb_corals min: 0 max: 10 category: "Corals";
	parameter "Fish that fit in a coral" var: coral_capacity min: 0 max: 100 category: "Corals";

	output {
		// 3d for the 'keystone' only, everything is flat and seen from above
		display "Ocean" type: 3d background: background_color axes: false {
			camera #default locked: true;
			// The last layers are raised by a hair (a fraction of the size of the world): in 3d, the order of the
			// layers does not guarantee that they hide the ones before them
			species fish;
			species coral;
			// 'sharks' rather than the species shark, to draw the ones of the models importing this one too
			agents "sharks" value: sharks position: {0, 0, 0.006};
			graphics "kept clear" position: {0, 0, 0.012} {
				loop place over: world.kept_clear() {
					draw place color: background_color;
				}
			}
			graphics "edges" visible: show_edges position: {0, 0, 0.018} {
				list<point> corners <- [{0, 0}, {world_size, 0}, {world_size, world_size}, {0, world_size}];
				draw line(corners + first(corners)) + outline_width / 2 color: #black;
				draw line([corners[0], corners[2]]) + outline_width / 2 color: #black;
				draw line([corners[1], corners[3]]) + outline_width / 2 color: #black;
			}
		}
		monitor "Scared fish" value: fish count each.scared;
		monitor "Hidden fish" value: fish count each.hidden;
	}
}

experiment sharks_and_fish parent: ocean type: gui {
	parameter "Number of sharks" var: nb_sharks min: 0 max: 10 category: "Sharks";
}

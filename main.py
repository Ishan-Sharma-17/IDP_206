from machine import Pin, PWM, ADC, Timer
from utime import sleep_ms
from path_finding import create_graph, find_path
from motor import Motor
from button import ToggleButton
from led import LED
from servo import Servo
import time

line_left = Pin(11, Pin.IN) #Left-most line sensor
line_leftMid = Pin(10, Pin.IN) #Left middle line sensor
line_right= Pin(9, Pin.IN) #Right-most line sensor
line_rightMid = Pin(8, Pin.IN) #Right middle line sensor

motorleft = Motor(dirPin=4, PWMPin=5)
motorright = Motor(dirPin=7, PWMPin=6)

start_button = ToggleButton(22, on_change=Motor.set_enabled, active_low=True)

#TODO: Verify these pin numbers for LED
yellow_LED = LED(12, 400, "Yellow", start_button)
red_LED = LED(16, 400, "Red", start_button)
green_LED = LED(14, 400, "Green", start_button)

hall_sensor = ADC(Pin(28))
ir_sensor = Pin(26, Pin.IN)

servo_vertical = Servo(Pin(13)) #For vertical movement
servo_horizontal = Servo(Pin(15)) #For grabbing box

holding_box = False

GRAB_MIN = 26
GRAB_MAX = 180

VERT_MIN = 0
INITIAL_VERT_UPPER = 5   # height when gripping on the upper level
INITIAL_VERT_LOWER = 10  # height when gripping on the lower level
VERT_UPPER = INITIAL_VERT_UPPER + 10  # lift after grabbing from the upper level
VERT_LOWER = INITIAL_VERT_LOWER + 3   # lift after grabbing from the lower level

RIGHT_MOTOR_SPEED = 98
LEFT_MOTOR_SPEED = 100
LINE_CORRECTION_FACTOR = 0.6

# Slowing down on the final leg into a dead end (racks and drop zones)
DEAD_END_SLOWDOWN_MS = 1400   # drive at full speed for this long, then slow down
DEAD_END_SPEED_FACTOR = 0.7   # fraction of normal speed once slowed down

# After driving straight through a junction, ignore junction sensing for this long
# (line following keeps running) so the same junction isn't detected twice
STRAIGHT_THROUGH_GUARD_MS = 300

TURN_APPROACH_TIME = {"S0": 0.6, "S0_SOUTH": 0.40, "LOADING_NS": 0.6, "C1": 0.6, "C2": 0.6, "C3": 0.6, "C4": 0.6, "C5": 0.6, "C6": 0.6, "AC": 0.4, "BC": 0.4,
                      "RACK_STEP_LEFT": 0.45, "RACK_STEP_RIGHT": 0.5}  # blind drive between rows in step_to_next_rack, by blind turn direction
DEFAULT_TURN_APPROACH_TIME = 0.45
SENSOR_DEAD_TIME = {"C1": 0.55, "C2": 0.55, "C3": 0.55, "C4": 0.55, "C5": 0.55, "C6": 0.55}
DEFAULT_SENSOR_DEAD_TIME = 0.5
BAY_OCCUPIED = {"NL1": 0, "NL2": 0, "SL1": 0, "SL2":0}

# Rack-to-rack stepping
RACK_STEP_REVERSE_TIME = {"U": 1.10, "L": 1}  # how long to back out of an empty rack before turning whilst doing the new-search-rack function
TURN_90_BLIND_TIME_LEFT = 0.7   # pivot time in turn_90_blind for roughly 90 degrees, turning left
TURN_90_BLIND_TIME_RIGHT = 0.6  # pivot time in turn_90_blind for roughly 90 degrees, turning right
RACK_STEP_SLOWDOWN_MS = 300    # time on the new line at full speed before slowing down for the dead end

# Run timer
RUN_TIME_MS = 5 * 60 * 1000     # total time allowed for the run
MIN_TIME_LEFT_MS = 40 * 1000    # coming back from an upper rack, only carry on past S0 if there is more than this left
TIME_PRINT_MS = 5000            # how often to print the elapsed time
run_start_ms = 0                # set when the start button is pressed
out_of_time = False             # set when the time check at S0 ends the run

#Sensor Functions
def get_line_vals():
    left = line_left.value()
    right = line_right.value()
    leftMid = line_leftMid.value()
    rightMid = line_rightMid.value()
    return (left, right, leftMid, rightMid)

def detect_box(level):
    # Average a fixed number of readings so a single noisy spike can't decide the colour
    HALL_SAMPLES = 40
    total = 0
    for _ in range(HALL_SAMPLES):
        total += hall_sensor.read_u16() - 38500
        sleep_ms(10)  # 40 samples x 10 ms = ~0.4 s of readings
    avg_reading = total / HALL_SAMPLES

    next_dest = ""
    if (avg_reading > 2000):
        red_LED.on()
        if BAY_OCCUPIED.get("NL1") == 0:
            next_dest = "NL1"
            BAY_OCCUPIED["NL1"] = 1
        else:
            next_dest = "NL2"
            BAY_OCCUPIED["NL2"] = 1
        grab_box(level)
    elif (avg_reading < 1400):
        green_LED.on()
        if BAY_OCCUPIED.get("SL1") == 0:
            next_dest = "SL1"
            BAY_OCCUPIED["SL1"] = 1
        else:
            next_dest = "SL2"
            BAY_OCCUPIED["SL2"] = 1
        grab_box(level)
    return next_dest

def wait_for_ir():
    motorright.Forward(0)
    motorleft.Forward(0)
    while ir_sensor.value() != 0:
        pass
    motorright.Forward(RIGHT_MOTOR_SPEED)
    motorleft.Forward(LEFT_MOTOR_SPEED)

#Time functions
def wait(seconds):
    """Like sleep(), but the clock is frozen while the robot is stopped,
    so a timed move carries on for its remaining time after a restart."""
    remaining_ms = int(seconds * 1000)
    while remaining_ms > 0:
        sleep_ms(10)
        if start_button.on:
            remaining_ms -= 10

def wait_for_start():    
    while not start_button.on:
        sleep_ms(10)

def elapsed_run_ms():
    """Time since the run started. Unlike wait(), this keeps counting while the
    robot is paused with the button."""
    return time.ticks_diff(time.ticks_ms(), run_start_ms)

def print_run_time(_timer):
    print("Time: {:.1f} s".format(elapsed_run_ms() / 1000))


def grab_box(level="L"): #Default level is lower level, "U" = upper level
    # creep forward a little past the dead end so the box is inside the gripper
    global holding_box
    holding_box = True
    motorleft.off()
    motorright.off()
    servo_vertical.set_angle(INITIAL_VERT_UPPER if level == "U" else INITIAL_VERT_LOWER)
    wait(0.3)  # let the vertical servo reach its height before gripping
    servo_horizontal.set_angle(GRAB_MIN)
    wait(1)
    if level == "U":
        servo_vertical.set_angle(VERT_UPPER)
    else:
        servo_vertical.set_angle(VERT_LOWER)

def drop_box():
    global holding_box
    holding_box = False
    servo_vertical.set_angle(VERT_MIN)
    wait(0.5)
    servo_horizontal.set_angle(GRAB_MAX)
    wait(0.5)
    red_LED.off()
    green_LED.off()

def initialize_servos():
    red_LED.off()
    green_LED.off()
    servo_horizontal.set_angle(GRAB_MAX)
    wait(1)
    servo_vertical.set_angle(VERT_MIN)

#Navigation Functions
def turn_90(motorleft, motorright, turn_left, node=None, speed=100):
    """Pivot until the middle sensors lose and then reacquire the line."""

    motorleft.Forward(LEFT_MOTOR_SPEED)
    motorright.Forward(RIGHT_MOTOR_SPEED)

    wait(TURN_APPROACH_TIME.get(node, DEFAULT_TURN_APPROACH_TIME))

    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    wait(0.1) # Just in case

    if turn_left:
        motorleft.Reverse(speed)
        motorright.Forward(speed)
    else:
        motorleft.Forward(speed)
        motorright.Reverse(speed)
    
    wait(SENSOR_DEAD_TIME.get(node, DEFAULT_SENSOR_DEAD_TIME)) # Turn for that long, then check if the middle sensors have reacquired the line
    # Keep pivoting until either middle sensor finds the new line
    while (line_leftMid.value() == 0 and not turn_left) or (line_rightMid.value() == 0 and turn_left):
        # Pivot toward the turn
        if turn_left:
            motorleft.Reverse(speed)
            motorright.Forward(speed)
        else:
            motorleft.Forward(speed)
            motorright.Reverse(speed)

    # Stop the motors
    motorleft.off()
    motorright.off()

# Centre-column junctions where a 90-degree pivot sweeps over an extra line first,
# so get_somewhere uses turn_90_second_line there instead of turn_90
SECOND_LINE_TURN_NODES = ("C1", "C2", "C3", "C4", "C5", "C6")

def is_second_line_turn(nodes, progress):
    """True when turning at a centre-column node towards another centre-column node."""
    if progress + 1 >= len(nodes):
        return False
    return nodes[progress] in SECOND_LINE_TURN_NODES and nodes[progress + 1] in SECOND_LINE_TURN_NODES

def turn_90_second_line(motorleft, motorright, turn_left, node=None, speed=100):
    """Like turn_90, but ignores the first line the leading middle sensor crosses
    and stops on the second one. For junctions where the pivot sweeps over an
    extra line before reaching the one we want (e.g. on the upper level)."""

    motorleft.Forward(LEFT_MOTOR_SPEED)
    motorright.Forward(RIGHT_MOTOR_SPEED)

    wait(TURN_APPROACH_TIME.get(node, DEFAULT_TURN_APPROACH_TIME))  # Stop after the robot has passed the edge

    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    wait(0.1) # Just in case

    if turn_left:
        motorleft.Reverse(speed)
        motorright.Forward(speed)
    else:
        motorleft.Forward(speed)
        motorright.Reverse(speed)

    wait(0.2) # Short blind turn to get off the line we started on

    # The middle sensor on the side we're turning towards meets each new line first
    leading_sensor = line_rightMid if turn_left else line_leftMid

    # Count lines by their leading edge (sensor goes off-line -> on-line). Requiring an
    # off-line reading first means a sensor still on the starting line isn't counted.
    lines_seen = 0
    was_on_line = True
    while lines_seen < 2:
        on_line = leading_sensor.value() == 1
        if on_line and not was_on_line:
            lines_seen += 1
        was_on_line = on_line

    # Stop the motors
    motorleft.off()
    motorright.off()

def turn_180(motorleft, motorright, turn_left, speed=90):
    """Pivot until the middle sensors lose and then reacquire the line."""
    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    wait(0.5)
    if not turn_left:
        motorleft.Forward(speed)
        motorright.Reverse(speed)
        wait(1.2)
    else:
        motorright.Forward(speed)
        motorleft.Reverse(speed)
        wait(1.4)

    

    # ensure crossroads do not mess up by immediately detecting left and right mid sensors
    while (line_leftMid.value() or line_rightMid.value()):
        if turn_left:
            motorleft.Reverse(speed)
            motorright.Forward(speed)
        else:
            motorleft.Forward(speed)
            motorright.Reverse(speed)

    # Keep pivoting until either middle sensor finds the new line
    while (line_rightMid.value() == 0 and not turn_left) or (line_leftMid.value() == 0 and turn_left):
        # Pivot toward the turn
        if turn_left:
            motorleft.Reverse(speed)
            motorright.Forward(speed)
        else:
            motorleft.Forward(speed)
            motorright.Reverse(speed)

    # Stop the motors
    motorleft.off()
    motorright.off()

def approach_node(node, heading):
    """Key for TURN_APPROACH_TIME when the approach time depends on the heading."""
    if node == "S0" and heading == 2:
        return "S0_SOUTH"  # arrived at S0 from SC
    # Loading area junctions (map S1/S2 = BS1/BS2 here): 0.6 s when facing North or South,
    # otherwise they use DEFAULT_TURN_APPROACH_TIME (0.45 s)
    if node in ("BS1", "BS2", "N1", "N2") and (heading == 0 or heading == 2):
        return "LOADING_NS"
    return node

def get_somewhere(source, dest, heading_initial):
    """Drive from source to dest. Returns (heading, node we stopped at).
    Coming from an upper rack, the time left is checked at S0. If there isn't enough,
    the robot stops there instead of carrying on to dest, and out_of_time is set."""
    global out_of_time
    next_dest = ""

    # Starting from a rack node (e.g. "B2L" or "B2U"): back out of it before navigating
    if source[-1] == "L" or source[-1] == "U":
        motorleft.Reverse(LEFT_MOTOR_SPEED)
        motorright.Reverse(RIGHT_MOTOR_SPEED)
        if holding_box:
            wait(0.48)  # back out a bit more when holding a box so it clears the rack
        else:
            wait(0.4)
        motorleft.Forward(0)
        motorright.Forward(0)

    # Starting from a drop zone (e.g. "SL1"): reverse until an outer sensor finds the line,
    # then navigate from the junction we've backed onto
    elif source[1] == "L":
        motorleft.Reverse(LEFT_MOTOR_SPEED)
        motorright.Reverse(RIGHT_MOTOR_SPEED)
        wait(0.5)
        while (line_left.value() != 1 and line_right.value() != 1):
            motorleft.Reverse(LEFT_MOTOR_SPEED)
            motorright.Reverse(RIGHT_MOTOR_SPEED)

        motorleft.Forward(0)
        motorright.Forward(0)

        if (source == "SL2"): source = "BS2"
        elif (source == "SL1"): source = "BS1"
        elif (source == "NL2"): source = "N2"
        elif (source == "NL1"): source = "N1"

    # create graph, this is a test ideally this should be passed
    # find_path returns two lists: the nodes along the route, and the heading to travel from each node to the next
    GRAPH = create_graph()
    nodes, headings = find_path(GRAPH, source, dest)
    heading = heading_initial  # 0 = North, 1 = East, 2 = South, 3 = West
    progress = 0
    curr_node = nodes[progress]
    prev_180 = False
    guard_ms = 0  # see STRAIGHT_THROUGH_GUARD_MS

    while (curr_node != dest):
        # turn until facing the correct direction
        while heading != headings[progress]:
            if ((heading - headings[progress]) % 4) == 1:
                # Decide on the second-line turn at the node we're actually turning at,
                # before the prev_180 skip moves progress on (otherwise C2 -> C1 checks C1 -> SC)
                second_line = is_second_line_turn(nodes, progress)
                if (prev_180 and nodes[0] not in ("A1L", "B1L", "A1U", "B1U")):
                    progress += 1
                    prev_180 = False
                if second_line:
                    turn_90_second_line(motorleft, motorright, turn_left=True, node=nodes[progress])
                else:
                    turn_90(motorleft, motorright, turn_left=True, node=approach_node(nodes[progress], heading))
                heading = (heading - 1) % 4
            elif ((heading - headings[progress]) % 4) == 3:
                second_line = is_second_line_turn(nodes, progress)  # see comment above
                if (prev_180 and nodes[0] not in ("A1L", "B1L", "A1U", "B1U")):
                    progress += 1
                    prev_180 = False
                if second_line:
                    turn_90_second_line(motorleft, motorright, turn_left=False, node=nodes[progress])
                else:
                    turn_90(motorleft, motorright, turn_left=False, node=approach_node(nodes[progress], heading))
                heading = (heading + 1) % 4
            else:
                prev_180 = True
                if nodes[progress]=="A6U" or nodes[progress]=="B1U" or nodes[progress]=="B6L":
                    turn_180(motorleft, motorright, turn_left=True)
                else:
                    turn_180(motorleft, motorright, turn_left=False)
                heading = (heading + 2) % 4

        if (curr_node == "S0" and nodes[progress + 1] == "SC"):
            wait_for_ir()
        # a dead end has only one neighbour; only then treat losing the line as arriving,
        # so drifting off the line elsewhere doesn't count as a junction
        next_is_dead_end = len(GRAPH[nodes[progress + 1]]) == 1

        # only start looking for a junction once both outer sensors have been off the line,
        # so the junction we start on (or just turned at) isn't counted again
        armed = False

        # On a dead-end leg, slow down after DEAD_END_SLOWDOWN_MS of driving so the robot
        # overshoots the end of the line less. Time only counts while the robot is running,
        # so pausing with the button doesn't use it up.
        speed_scale = 1.0
        driven_ms = 0
        last_tick = time.ticks_ms()

        # Upper-rack spurs are shorter, so start slowing down 1000 ms sooner there
        slowdown_ms = DEAD_END_SLOWDOWN_MS
        if nodes[progress + 1][-1] == "U":
            slowdown_ms -= 500

        # Just passed SC coming from S0: 0.5 s after SC, drive blind straight for 0.5 s
        after_sc = (curr_node == "SC" and progress > 0 and nodes[progress - 1] == "S0")
        sc_ms = 0

        # wait until you hit a left or right trigger, this means you are at a junction
        while True:
            left, right, leftMid, rightMid = get_line_vals()

            # Time only counts while the robot is running, like wait()
            now = time.ticks_ms()
            elapsed_ms = 0
            if start_button.on:
                elapsed_ms = time.ticks_diff(now, last_tick)
            last_tick = now
            sc_ms += elapsed_ms

            if guard_ms > 0:
                # Just went straight through a junction: keep line following but ignore
                # the sensors for junction detection so it isn't counted twice
                guard_ms -= elapsed_ms
            else:
                if not left and not right:
                    armed = True
                if (armed and (left or right)) or (next_is_dead_end and not leftMid and not rightMid):
                    break

                if next_is_dead_end:
                    driven_ms += elapsed_ms
                    if driven_ms >= slowdown_ms:
                        speed_scale = DEAD_END_SPEED_FACTOR

            left_speed = LEFT_MOTOR_SPEED * speed_scale
            right_speed = RIGHT_MOTOR_SPEED * speed_scale

            if after_sc and 500 <= sc_ms < 1000:
                motorleft.Forward(left_speed)
                motorright.Forward(right_speed)
            # Line correction using only the two middle sensors.
            elif leftMid == 1 and rightMid == 1:
                motorleft.Forward(left_speed)
                motorright.Forward(right_speed)
            elif leftMid == 1 and rightMid == 0:
                motorleft.Forward(left_speed * LINE_CORRECTION_FACTOR)
                motorright.Forward(right_speed)
            elif leftMid == 0 and rightMid == 1:
                motorleft.Forward(left_speed)
                motorright.Forward(right_speed * LINE_CORRECTION_FACTOR)

        # reached destination, update current node
        progress += 1
        curr_node = nodes[progress]

        # Back at S0 from an upper rack: only carry on if there's enough time left
        if curr_node == "S0" and source[-1] == "U":
            time_left_ms = RUN_TIME_MS - elapsed_run_ms()
            print("Time check at S0: {:.1f} s left".format(time_left_ms / 1000))
            if time_left_ms > MIN_TIME_LEFT_MS:
                print("Enough time, carrying on")
            else:
                print("Not enough time, stopping at S0")
                out_of_time = True
                dest = "S0"  # end the route here
                # Box colour LEDs off; main() switches the yellow one off once it has stopped
                red_LED.off()
                green_LED.off()

        # Going straight through this junction: start the next leg with the guard timer
        # instead of a blocking wait, so line following carries on over the junction
        guard_ms = 0
        if ((curr_node != dest) and (headings[progress] == heading)):
            guard_ms = STRAIGHT_THROUGH_GUARD_MS #TODO this might be too long / short

    motorleft.Forward(0)
    motorright.Forward(0)

    # Stop at the destination; any backing out happens at the start of the next call
    next_dest = curr_node

    return heading, next_dest

def turn_90_blind(motorleft, motorright, turn_left, speed=100):
    """Pivot on the spot by roughly 90 degrees, timed with no line sensing.
    Used where the sensors end up past the line we'd want to stop on."""
    if turn_left:
        motorleft.Reverse(speed)
        motorright.Forward(speed)
    else:
        motorleft.Forward(speed)
        motorright.Reverse(speed)

    if turn_left:
        wait(TURN_90_BLIND_TIME_LEFT)
    else:
        wait(TURN_90_BLIND_TIME_RIGHT)

    # Stop the motors
    motorleft.off()
    motorright.off()
    wait(0.1) # Just in case

def follow_line_to_dead_end(slowdown_ms):
    """Line-follow until both middle sensors lose the line (the end of a rack spur),
    slowing down after slowdown_ms of driving. Same correction as get_somewhere."""
    seen_line = False
    speed_scale = 1.0
    driven_ms = 0
    last_tick = time.ticks_ms()

    while True:
        left, right, leftMid, rightMid = get_line_vals()
        if leftMid == 1 or rightMid == 1:
            seen_line = True
        elif seen_line:
            break  # line ran out: we're at the dead end

        now = time.ticks_ms()
        if start_button.on:
            driven_ms += time.ticks_diff(now, last_tick)
        last_tick = now
        if driven_ms >= slowdown_ms:
            speed_scale = DEAD_END_SPEED_FACTOR

        left_speed = LEFT_MOTOR_SPEED * speed_scale
        right_speed = RIGHT_MOTOR_SPEED * speed_scale

        if leftMid == 1 and rightMid == 1:
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed)
        elif leftMid == 1 and rightMid == 0:
            motorleft.Forward(left_speed * LINE_CORRECTION_FACTOR)
            motorright.Forward(right_speed)
        elif leftMid == 0 and rightMid == 1:
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed * LINE_CORRECTION_FACTOR)
        else:
            # Not on the line yet (only just finished turning): creep straight
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed)

    motorleft.off()
    motorright.off()

def step_to_next_rack(heading, level, next_num):
    """From the dead end of an empty rack, move over to the next rack one row
    further north without going back through the junctions:
    back out, blind 90 turn towards the next row, blind drive forward,
    90 turn back onto the next row's line, then follow it into the rack.
    The robot finishes facing the same way it started (East or West)."""
    turn_left = (heading == 1) # True if heading is East, False if West

    # 1. Back out of the rack along the current line
    motorleft.Reverse(LEFT_MOTOR_SPEED)
    motorright.Reverse(RIGHT_MOTOR_SPEED)
    wait(RACK_STEP_REVERSE_TIME[level])
    motorleft.off()
    motorright.off()
    wait(0.1)

    # 2. Blind 90 turn to face North. The sensors swing past the next row's line,
    #    so there's nothing to stop on.
    turn_90_blind(motorleft, motorright, turn_left)

    # Blind drive length depends on which way the blind turn went
    if turn_left:
        step_node = "RACK_STEP_LEFT"
    else:
        step_node = "RACK_STEP_RIGHT"

    # 3 + 4. Drive forward blind
    #    and turn back to face the rack. Sweeping round, the sensors cross the row
    #    above first, so skip it and stop on the second line. Row 6 has no row above,
    #    so there the first line is the one we want.
    if next_num < 6:
        turn_90(motorleft, motorright, turn_left=not turn_left, node=step_node)
    else:
        turn_90(motorleft, motorright, turn_left=not turn_left, node=step_node)

    # 5. Follow the new line into the rack
    follow_line_to_dead_end(RACK_STEP_SLOWDOWN_MS)

def new_search_rack(heading, curr, level, side):
    """Search racks side+1+level up to side+6+level in order (e.g. B1U, B2U ... B6U).
    Drives to rack 1 with get_somewhere, then steps straight between neighbouring
    racks instead of going back through the junctions. Once a box is found it
    delivers it with the normal get_somewhere route. If the time check at S0 sets
    out_of_time, it stops there still holding the box.
    Returns (success, heading, curr); success is 1 if a box was delivered, otherwise 0."""
    heading, curr = get_somewhere(curr, side + "1" + level, heading)

    for num in range(1, 7):
        if num > 1:
            step_to_next_rack(heading, level, num)
            curr = side + str(num) + level  # keep the BFS position in sync

        next_dest = detect_box(level)
        if next_dest != "":
            heading, curr = get_somewhere(curr, next_dest, heading)
            if out_of_time:
                return 0, heading, curr  # Stopped at S0, keep hold of the box
            drop_box()
            return 1, heading, curr  # Success

    heading, curr = get_somewhere(curr, "S0", heading)
    return 0, heading, curr

def optimal_rack_search(heading, curr):
    """Search all four racks, choosing the order from where each box is dropped.
    Then search upper rack A again for a fifth box.
    Ends early at S0, without moving the servos, if out_of_time is set.
    Returns (heading, curr) after the last rack."""
    # 1st: always upper rack A
    success, heading, curr = new_search_rack(heading, curr, "U", "A")
    if out_of_time:
        return heading, curr
    initialize_servos()

    # 2nd: the lower rack on the side we dropped the box
    # (green -> SL -> lower B, red -> NL -> lower A). No box found: lower A.
    if curr in ("SL1", "SL2"):
        second, other = "B", "A"
        other_bays = ("NL1", "NL2")
    else:
        second, other = "A", "B"
        other_bays = ("SL1", "SL2")
    success, heading, curr = new_search_rack(heading, curr, "L", second)
    initialize_servos()

    # 3rd and 4th: if the box went to the other side, search the lower rack there and
    # then the middle (upper B). Same side or no box found: middle first.
    if curr in other_bays:
        success, heading, curr = new_search_rack(heading, curr, "L", other)
        initialize_servos()
        success, heading, curr = new_search_rack(heading, curr, "U", "B")
        if out_of_time:
            return heading, curr
    else:
        success, heading, curr = new_search_rack(heading, curr, "U", "B")
        if out_of_time:
            return heading, curr
        initialize_servos()
        success, heading, curr = new_search_rack(heading, curr, "L", other)
    initialize_servos()

    # 5th: go back to upper rack A for a fifth box. If all four bays have been
    # used, mark them all as free again first.
    if all(BAY_OCCUPIED.values()):
        for bay in BAY_OCCUPIED:
            BAY_OCCUPIED[bay] = 0
    success, heading, curr = new_search_rack(heading, curr, "U", "A")

    return heading, curr

def main():
    initialize_servos()
    heading, curr = optimal_rack_search(0, "S0")

    get_somewhere(curr, "S0", heading)

    motorleft.Forward(80)
    motorright.Forward(80)
    wait(0.2)
    motorright.Forward(0)
    motorleft.Forward(0)

    # Run finished: stop the yellow LED's flash timer and switch it off for good
    yellow_LED._timer.deinit()
    yellow_LED.off()

if __name__ == "__main__":
    red_LED.off()
    green_LED.off()
    yellow_LED.off()
    wait_for_start()  # boots in the off state; first press starts the run
    run_start_ms = time.ticks_ms()
    time_print_timer = Timer(period=TIME_PRINT_MS, mode=Timer.PERIODIC, callback=print_run_time)
    try:
        main()
    finally:
        time_print_timer.deinit()  # stop printing, even if the program is interrupted
    print("Run finished: {:.1f} s".format(elapsed_run_ms() / 1000))
    # Run finished: return to the off state
    start_button.on = False
    Motor.set_enabled(False)
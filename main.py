from machine import Pin, PWM, ADC
from utime import sleep_ms
from path_finding import create_graph, find_path
from motor import Motor
from button import ToggleButton
from led import LED
from servo import Servo

line_left = Pin(11, Pin.IN) #Left-most line sensor
line_leftMid = Pin(10, Pin.IN) #Left middle line sensor
line_right= Pin(9, Pin.IN) #Right-most line sensor
line_rightMid = Pin(8, Pin.IN) #Right middle line sensor

motorleft = Motor(dirPin=4, PWMPin=5)
motorright = Motor(dirPin=7, PWMPin=6)

start_button = ToggleButton(22, on_change=Motor.set_enabled, active_low=True)

#TODO: Verify these pin numbers for LED
yellow_LED = LED(12, 400, "Yellow", start_button)
red_LED = LED(14, 400, "Red", start_button)
green_LED = LED(16, 400, "Green", start_button)

hall_sensor = ADC(Pin(28))

servo_vertical = Servo(Pin(13)) #For vertical movement
servo_horizontal = Servo(Pin(15)) #For grabbing box

#TODO: Configure these values
GRAB_MIN = 20
GRAB_MAX = 180

VERT_MIN = 0
VERT_UPPER = 10  # lift when grabbing from the upper level
VERT_LOWER = 3   # lift when grabbing from the lower level

RIGHT_MOTOR_SPEED = 78
LEFT_MOTOR_SPEED = 80
TURN_SPEED_FACTOR = 0.7

#Sensor Functions
def get_line_vals():
    left = line_left.value()
    right = line_right.value()
    leftMid = line_leftMid.value()
    rightMid = line_rightMid.value()
    return (left, right, leftMid, rightMid)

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

def detect_box():
    hall_reading = hall_sensor.read_u16() - 40000
    if (hall_reading > 5000):
        #red_LED.on()
        next_dest = "NL1"
        grab_box()
    elif (hall_reading < -5000):
        #green_LED.on()
        next_dest = "SL1"
        grab_box()
    else:
        next_dest="" #TODO
    return next_dest

def grab_box(level="L"): #Default level is lower level, "U" = upper level
    # creep forward a little past the dead end so the box is inside the gripper
    motorleft.Forward(50)
    motorright.Forward(50)
    wait(0.8)  #TODO: tune - how long to creep forward before grabbing
    motorleft.off()
    motorright.off()

    servo_horizontal.set_angle(GRAB_MIN)
    wait(1)
    if level == "U":
        servo_vertical.set_angle(VERT_UPPER)
    else:
        servo_vertical.set_angle(VERT_LOWER)

def drop_box():
    servo_vertical.set_angle(VERT_MIN)
    wait(0.5)
    servo_horizontal.set_angle(GRAB_MAX)
    wait(0.5)
def initialize_servos():
    servo_horizontal.set_angle(GRAB_MAX)
    wait(1)
    servo_vertical.set_angle(VERT_MIN)

#Navigation Functions
def turn_90(motorleft, motorright, turn_left, speed=70):
    """Pivot until the middle sensors lose and then reacquire the line."""

    motorleft.Forward(LEFT_MOTOR_SPEED)
    motorright.Forward(RIGHT_MOTOR_SPEED)

    wait(0.60)  # Stop after the robot has passed the edge

    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    wait(0.5)

    if turn_left:
        motorleft.Reverse(speed)
        motorright.Forward(speed)
    else:
        motorleft.Forward(speed)
        motorright.Reverse(speed)
    
    wait(0.9) # Turn for that long, then check if the middle sensors have reacquired the line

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

def turn_180(motorleft, motorright, turn_left, speed=70):
    """Pivot until the middle sensors lose and then reacquire the line."""
    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    wait(0.5)

    motorleft.Forward(speed)
    motorright.Reverse(speed)

    wait(1.7)

    # ensure crossroads do not mess up by immediately detecting left and right mid sensors
    while (line_leftMid.value() or line_rightMid.value()):
        if turn_left:
            motorleft.Reverse(speed)
            motorright.Forward(speed)
        else:
            motorleft.Forward(speed)
            motorright.Reverse(speed)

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

def get_somewhere(source, dest, heading_initial):
    next_dest = ""

    # Starting from a rack node (e.g. "B2L"): back out of it before navigating
    if source[-1] == "L" or source[-1] == "U":
        #next_dest = detect_box()
        motorleft.Reverse(50)
        motorright.Reverse(50)
        wait(1.5)  # 1.2 + 0.3 to undo the creep forward in grab_box()
        motorleft.Forward(0)
        motorright.Forward(0)

    # Starting from a drop zone (e.g. "SL1"): reverse until an outer sensor finds the line,
    # then navigate from the junction we've backed onto
    elif source[1] == "L":
        motorleft.Reverse(50)
        motorright.Reverse(50)
        wait(1)
        while (line_left.value() != 1 and line_right.value() != 1):
            motorleft.Reverse(50)
            motorright.Reverse(50)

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

    while (curr_node != dest):
        # turn until facing the correct direction
        while heading != headings[progress]:
            if ((heading - headings[progress]) % 4) == 1:
                if (prev_180 and nodes[0] not in ("A1L", "B1L", "A1U", "B1U")):
                    progress += 1
                    prev_180 = False
                turn_90(motorleft, motorright, turn_left=True)
                heading = (heading - 1) % 4
            elif ((heading - headings[progress]) % 4) == 3:
                if (prev_180 and nodes[0] not in ("A1L", "B1L", "A1U", "B1U")):
                    progress += 1
                    prev_180 = False
                turn_90(motorleft, motorright, turn_left=False)
                heading = (heading + 1) % 4
            else:
                prev_180 = True
                turn_180(motorleft, motorright, turn_left=False)
                heading = (heading + 2) % 4

        # a dead end has only one neighbour; only then treat losing the line as arriving,
        # so drifting off the line elsewhere doesn't count as a junction
        next_is_dead_end = len(GRAPH[nodes[progress + 1]]) == 1

        # only start looking for a junction once both outer sensors have been off the line,
        # so the junction we start on (or just turned at) isn't counted again
        armed = False

        # wait until you hit a left or right trigger, this means you are at a junction
        while True:
            left, right, leftMid, rightMid = get_line_vals()
            if not left and not right:
                armed = True
            if (armed and (left or right)) or (next_is_dead_end and not leftMid and not rightMid):
                break

            # Line correction using only the two middle sensors.
            if leftMid == 1 and rightMid == 1:
                motorleft.Forward(LEFT_MOTOR_SPEED)
                motorright.Forward(RIGHT_MOTOR_SPEED)
            elif leftMid == 1 and rightMid == 0:
                motorleft.Forward(LEFT_MOTOR_SPEED * TURN_SPEED_FACTOR)
                motorright.Forward(RIGHT_MOTOR_SPEED)
            elif leftMid == 0 and rightMid == 1:
                motorleft.Forward(LEFT_MOTOR_SPEED)
                motorright.Forward(RIGHT_MOTOR_SPEED * TURN_SPEED_FACTOR)

        # reached destination, chill for a bit, update current node
        progress += 1
        curr_node = nodes[progress]

        if ((curr_node != dest) and (headings[progress] == heading)):
            wait(0.3) #TODO this wait() might be too long / short

    motorleft.Forward(0)
    motorright.Forward(0)

    # Stop at the destination; any backing out happens at the start of the next call
    next_dest = curr_node

    return heading, next_dest

def search_rack(heading, curr, level="L", side="B"):
    order = ["6", "4", "2", "5", "3", "1"]
    for num in order:
        next = side + num + level
        heading, curr = get_somewhere(curr, next, heading)
        if curr[1] == "L":
            return 1
    get_somewhere(curr, "S0", heading)
    return 0

def main():
    initialize_servos()
    heading, dest = get_somewhere("S0", "A1U", heading_initial=0)
    grab_box(dest[-1])  # "U" = upper level, "L" = lower level
    heading, dest = get_somewhere(dest, "SL1", heading_initial=heading)
    drop_box()
    heading, dest = get_somewhere(dest, "S0", heading_initial=heading)

if __name__ == "__main__":
    wait_for_start()  # boots in the off state; first press starts the run
    main()
    # Run finished: return to the off state
    start_button.on = False
    Motor.set_enabled(False)
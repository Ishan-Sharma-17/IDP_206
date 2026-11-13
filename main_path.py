from machine import Pin, PWM
from utime import sleep
from path_finding import create_graph, find_path

line_left = Pin(11, Pin.IN) #Left-most line sensor
line_leftMid = Pin(10, Pin.IN) #Left middle line sensor
line_right= Pin(9, Pin.IN) #Right-most line sensor
line_rightMid = Pin(8, Pin.IN) #Right middle line sensor

class Motor:
    def __init__(self, dirPin, PWMPin):
        self.mDir = Pin(dirPin, Pin.OUT)  # set motor direction pin
        self.pwm = PWM(Pin(PWMPin))  # set motor pwm pin
        self.pwm.freq(1000)  # set PWM frequency
        self.pwm.duty_u16(0)  # set duty cycle - 0=off
        
    def off(self):
        self.pwm.duty_u16(0)
        
    def Forward(self, speed=100):
        self.mDir.value(0)                     # forward = 0 reverse = 1 motor
        self.pwm.duty_u16(int(65535 * speed / 100))  # speed range 0-100 motor

    def Reverse(self, speed=30):
        self.mDir.value(1)
        self.pwm.duty_u16(int(65535 * speed / 100))

    def drive(self, speed):
        """Drive at a speed from -100 to 100; positive moves the robot forward."""
        speed = max(-100, min(100, speed))
        if speed >= 0:
            self.Reverse(speed)
        else:
            self.Forward(-speed)


def turn_90(motorleft, motorright, turn_left, speed=70):
    """Pivot until the middle sensors lose and then reacquire the line."""

    motorleft.Forward(80)
    motorright.Forward(80)

    sleep(0.6)  # Stop after the robot has passed the edge

    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    sleep(0.5)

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

def test_line():
    motorleft = Motor(dirPin=4, PWMPin=5)
    motorright = Motor(dirPin=7, PWMPin=6)

    left_speed = 80
    right_speed = 80
    turn_speed_factor = 0.9

    sleep(1)

    while True:
        left, right, leftMid, rightMid = get_line_vals()

        # An outer sensor plus both middle sensors indicates a 90-degree turn.
        if left == 1:
            turn_90(motorleft, motorright, turn_left=True)
            continue
        elif right == 1:
            turn_90(motorleft, motorright, turn_left=False)
            continue

        # Line correction using only the two middle sensors.
        if leftMid == 1 and rightMid == 1:
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed)
        elif leftMid == 1 and rightMid == 0:
            motorleft.Forward(left_speed * turn_speed_factor)
            motorright.Forward(right_speed)
        elif leftMid == 0 and rightMid == 1:
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed * turn_speed_factor)

def get_line_vals():
    left = line_left.value()
    right = line_right.value()
    leftMid = line_leftMid.value()
    rightMid = line_rightMid.value()
    return (left, right, leftMid, rightMid)

def get_somewhere(source, dest, heading_initial):

    # declare motor objects and speeds
    motorleft = Motor(dirPin=4, PWMPin=5)
    motorright = Motor(dirPin=7, PWMPin=6)

    left_speed = 80
    right_speed = 80
    turn_speed_factor = 0.9
    
    # create graph, this is a test ideally this should be passed
    # find_path returns two lists: the nodes along the route, and the heading to travel from each node to the next
    GRAPH = create_graph()
    nodes, headings = find_path(GRAPH, source, dest)
    heading = heading_initial  # 0 = North, 1 = East, 2 = South, 3 = West
    progress = 0
    curr_node = nodes[progress]

    while curr_node != dest:

        # turn until facing the correct direction
        while heading != headings[progress]:
            if ((heading - headings[progress]) % 4) == 1:
                turn_90(motorleft, motorright, turn_left=True)
                heading = (heading - 1) % 4
            elif ((heading - headings[progress]) % 4) == 3:
                turn_90(motorleft, motorright, turn_left=False)
                heading = (heading + 1) % 4
            else:
                turn_90(motorleft, motorright, turn_left=True)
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
                motorleft.Forward(left_speed)
                motorright.Forward(right_speed)
            elif leftMid == 1 and rightMid == 0:
                motorleft.Forward(left_speed * turn_speed_factor)
                motorright.Forward(right_speed)
            elif leftMid == 0 and rightMid == 1:
                motorleft.Forward(left_speed)
                motorright.Forward(right_speed * turn_speed_factor)

        # reached destination, chill for a bit, update current node
        progress += 1
        curr_node = nodes[progress]

        # ensures no overshoot if it needs to turn
        if ((curr_node != dest) and (headings[progress] == heading)):
            sleep(0.5)

    motorleft.Forward(0)
    motorright.Forward(0)
    return heading

if __name__ == "__main__":
    test_line()

# The robot moves forward while following the line until all three sensors
# (both middle sensors and one outer sensor) detect the line. This triggers
# turn_90(), which first lets the robot continue forward until both middle
# sensors lose contact with the line. The motors then stop for 0.5 seconds,
# after which the robot pivots left or right until a middle sensor detects the
# new line. The turn loop ends, and the main line-correction algorithm resumes.
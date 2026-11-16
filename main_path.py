from machine import Pin, PWM
from utime import sleep

line_left = Pin(11, Pin.IN) #Left-most line sensor
line_leftMid = Pin(10, Pin.IN) #Left middle line sensor
line_right= Pin(9, Pin.IN) #Right-most line sensor
line_rightMid = Pin(8, Pin.IN) #Right middle line sensor

"""Node graph of the arena map.

Each red dot is a node. Edges are (start, destination, heading) where heading is
the direction travelled from start to destination:
    0 = North, 1 = East, 2 = South, 3 = West

Naming note: the map labels two different dots "S1" and two "S2" (the start box
corners and the right-hand column junctions for loading areas 3/4). The right-hand
column ones are renamed here to BS1 / BS2 to keep node names unique.
"""

from collections import deque

def create_graph():
    NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
    OPPOSITE = {NORTH: SOUTH, SOUTH: NORTH, EAST: WEST, WEST: EAST}

    # One direction of each physical line; the reverse is generated automatically.
    _BASE_EDGES = [
        # ---- Left column (top -> bottom) ----
        ("AE", "A6", SOUTH),
        ("A6", "A5", SOUTH),
        ("A5", "A4", SOUTH),
        ("A4", "A3", SOUTH),
        ("A3", "A2", SOUTH),
        ("A2", "A1", SOUTH),
        ("A1", "N2", SOUTH),
        ("N2", "N1", SOUTH),
        ("N1", "AC", SOUTH),

        # ---- Rack A shelves (left column -> rack A loading point) ----
        ("A6", "A6L", EAST),
        ("A5", "A5L", EAST),
        ("A4", "A4L", EAST),
        ("A3", "A3L", EAST),
        ("A2", "A2L", EAST),
        ("A1", "A1L", EAST),

        # ---- Loading areas 1 & 2 ----
        ("N2", "NL2", EAST),
        ("N1", "NL1", EAST),

        # ---- Centre column (top -> bottom) ----
        ("CE", "C6", SOUTH),
        ("C6", "C5", SOUTH),
        ("C5", "C4", SOUTH),
        ("C4", "C3", SOUTH),
        ("C3", "C2", SOUTH),
        ("C2", "C1", SOUTH),
        ("C1", "SC", SOUTH),

        # ---- Centre rows: AxU -> Cx -> BxU ----
        ("A6U", "C6", EAST), ("C6", "B6U", EAST),
        ("A5U", "C5", EAST), ("C5", "B5U", EAST),
        ("A4U", "C4", EAST), ("C4", "B4U", EAST),
        ("A3U", "C3", EAST), ("C3", "B3U", EAST),
        ("A2U", "C2", EAST), ("C2", "B2U", EAST),
        ("A1U", "C1", EAST), ("C1", "B1U", EAST),

        # ---- Rack B shelves (rack B loading point -> right column) ----
        ("B6L", "B6", EAST),
        ("B5L", "B5", EAST),
        ("B4L", "B4", EAST),
        ("B3L", "B3", EAST),
        ("B2L", "B2", EAST),
        ("B1L", "B1", EAST),

        # ---- Right column (top -> bottom) ----
        ("BE", "B6", SOUTH),
        ("B6", "B5", SOUTH),
        ("B5", "B4", SOUTH),
        ("B4", "B3", SOUTH),
        ("B3", "B2", SOUTH),
        ("B2", "B1", SOUTH),
        ("B1", "BS2", SOUTH),
        ("BS2", "BS1", SOUTH),
        ("BS1", "BC", SOUTH),

        # ---- Loading areas 3 & 4 ----
        ("SL2", "BS2", EAST),
        ("SL1", "BS1", EAST),

        # ---- Bottom corridor (left -> right) ----
        ("AC", "SA", EAST),
        ("SA", "S0", EAST),
        ("S0", "SB", EAST),
        ("SB", "BC", EAST),

        # ---- Start / finish box ----
        ("S2", "SC", EAST),
        ("SC", "S3", EAST),
        ("S2", "SA", SOUTH),
        ("SA", "S1", SOUTH),
        ("S3", "SB", SOUTH),
        ("SB", "S4", SOUTH),
        ("S1", "S4", EAST),
        ("SC", "S0", SOUTH),
    ]

    # Full edge list including 'going backwards'
    EDGES = _BASE_EDGES + [(b, a, OPPOSITE[h]) for a, b, h in _BASE_EDGES]

    # Create the actual graph from the edges
    GRAPH: dict[str, list[tuple[str, int]]] = {}
    for _a, _b, _h in EDGES:
        GRAPH.setdefault(_a, []).append((_b, _h))
        GRAPH.setdefault(_b, [])

    # for node in GRAPH:
    #     print("source:", node, "\ndestionations:", GRAPH[node], "\n")

    return GRAPH

def find_path(graph, source, dest):
    if source == dest:
        return [source], []

    parent = {source: None}
    q = deque([source], len(graph))  # MicroPython requires maxlen; the queue never holds more than every node

    while q:
        node = q.popleft()
        for next_node, h in graph[node]:
            if next_node in parent:
                continue
            parent[next_node] = (node, h)
            if next_node == dest:
                nodes, headings = [dest], []
                current = dest
                while parent[current] is not None:
                    prev, prev_heading = parent[current]
                    nodes.append(prev)
                    headings.append(prev_heading)
                    current = prev
                return nodes[::-1], headings[::-1]
            q.append(next_node)

    return None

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

    sleep(0.7)  # Stop after the robot has passed the edge

    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    sleep(0.5)

    if turn_left:
        motorleft.Reverse(speed)
        motorright.Forward(speed)
    else:
        motorleft.Forward(speed)
        motorright.Reverse(speed)
    
    sleep(0.75)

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

def turn_180(motorleft, motorright, turn_left, speed=70):
    """Pivot until the middle sensors lose and then reacquire the line."""
    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    sleep(0.5)

    motorleft.Forward(speed)
    motorright.Reverse(speed)

    sleep(1.5)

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

#Not used
def test_line():
    motorleft = Motor(dirPin=4, PWMPin=5)
    motorright = Motor(dirPin=7, PWMPin=6)

    left_speed = 80
    right_speed = 80
    turn_speed_factor = 0.6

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
    turn_speed_factor = 0.8
    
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
                if (prev_180 and curr_node[-2] != "1"):
                    progress += 1
                    prev_180 = False
                turn_90(motorleft, motorright, turn_left=True)
                heading = (heading - 1) % 4
            elif ((heading - headings[progress]) % 4) == 3:
                if (prev_180 and curr_node[-2] != "1"):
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

    if dest[-1] == "L":
        motorleft.Reverse(50)
        motorright.Reverse(50)
        sleep(0.5)
        motorleft.Forward(0)
        motorright.Forward(0)

    elif dest[1] == "L":
        motorleft.Forward(0)
        motorright.Forward(0)

        sleep(2)

        motorleft.Reverse(50)
        motorright.Reverse(50)
        sleep(1)
        while (line_left.value() != 1 and line_right.value() != 1):
            motorleft.Reverse(50)
            motorright.Reverse(50)
        
        motorleft.Forward(0)
        motorright.Forward(0)

        if (dest == "SL2"): return heading, "BS2"
        elif (dest == "SL1"): return heading, "BS1"
        elif (dest == "NL2"): return heading, "N2"
        elif (dest == "NL1"): return heading, "N1"


    return heading, dest

def main():
    heading, dest = get_somewhere("S0", "B5L", heading_initial=0)
    sleep(2)
    heading, dest = get_somewhere(dest, "SL2", heading_initial=heading)
    heading, dest = get_somewhere(dest, "S0", heading_initial=heading)
    # motorleft = Motor(dirPin=4, PWMPin=5)
    # motorright = Motor(dirPin=7, PWMPin=6)
    # turn_180(motorleft, motorright, turn_left=False)

if __name__ == "__main__":
    sleep(20)
    main()

# The robot moves forward while following the line until all three sensors
# (both middle sensors and one outer sensor) detect the line. This triggers
# turn_90(), which first lets the robot continue forward until both middle
# sensors lose contact with the line. The motors then stop for 0.5 seconds,
# after which the robot pivots left or right until a middle sensor detects the
# new line. The turn loop ends, and the main line-correction algorithm resumes.

#Robot needs to have its mass balanced for reliable functioning.
"""Potato and stone sorting conveyor simulation.

1000 objects travel along a 20-slot conveyor, about 1 in 10 of them a
stone. At the end of the belt a rotating paddle arm works out the angle to
each stone with atan2, swings to it and knocks it off before it lands with
the potatoes. The paddle swings faster when more stones are on the belt.
When two objects arrive at almost the same moment the paddle can only reach
the front one, so the back stone is counted as missed.

Run it to see how many stones were rejected and how many slipped through.
"""
import random
import math

#object class
class Object:
    def __init__(self, id, obj_type, x, y, ttl):
        self.id = id
        self.type = obj_type
        self.x = x
        self.y = y
        self.ttl = ttl

#conveyor setup
SIZE = 20
conveyor = [None] * SIZE

#outputs
fallen_potatoes = []
rejected_stones = []
missed_stones = []

#counters
nextID = 1
totalObjects = 0
potatoCount = 0
stoneCount = 0

#paddle parameters
paddle_x = 10
paddle_y = 0
L = 1   
qt = 0  
qt_speed_max = math.pi  
dt = 0.05   

#paddle tip calculation
def paddle_tip(qt):
    x_tip = paddle_x + L * math.cos(qt)
    y_tip = paddle_y + L * math.sin(qt)
    return x_tip, y_tip

#move paddle over time
def move_paddle_to(qt_target, duration):
    global qt
    steps = max(int(duration/dt),1)
    qt_start = qt
    step = 1
    while step <= steps:
        alpha = step / steps
        qt = qt_start + alpha * (qt_target - qt_start)
        x_tip, y_tip = paddle_tip(qt)
        yield qt, x_tip, y_tip
        step += 1

#count stones on conveyor
def stones_on_conveyor():
    count = 0
    for i in range(SIZE):
        obj = conveyor[i]
        if obj and obj.type == "stone":
            count += 1
    return count

#strike stone
def strike_stone(obj):
    dx = obj.x - paddle_x
    dy = obj.y - paddle_y
    qt_target = math.atan2(dy, dx)
    distance = math.sqrt(dx**2 + dy**2)

    #adaptive duration
    stone_load = stones_on_conveyor()
    speed_factor = max(0.2, 1 / (1 + stone_load))
    duration = max(0.05, distance / 5 * speed_factor)

    #move forward
    generator = move_paddle_to(qt_target, duration)
    while True:
        try:
            qt_step, x_tip, y_tip = next(generator)
            if math.hypot(obj.x - x_tip, obj.y - y_tip) <= L:
                rejected_stones.append(obj)
                break
        except StopIteration:
            break

    #move back
    generator = move_paddle_to(0, duration)
    while True:
        try:
            qt_step, x_tip, y_tip = next(generator)
        except StopIteration:
            break


#main loop
while totalObjects < 1000 or any(conveyor):

    #move conveyor forward
    i = SIZE - 1
    while i > 0:
        conveyor[i] = conveyor[i-1]
        i -= 1

    #stone limit
    max_stones_allowed = int(SIZE * 0.2)

    # generate new object
    if totalObjects < 1000:
        stones_current = stones_on_conveyor()
        if nextID % 10 == 0 and stones_current < max_stones_allowed:
            obj_type = "stone"
            stoneCount += 1
        else:
            obj_type = "potato"
            potatoCount += 1
        obj = Object(nextID, obj_type, random.uniform(0,1), 5, 0)
        conveyor[0] = obj
        nextID += 1
        totalObjects += 1
    else:
        conveyor[0] = None

    #update object positions
    index = 0
    while index < SIZE:
        obj = conveyor[index]
        if obj:
            obj.x += 0.5
            obj.y -= 0.25
            obj.ttl += 1
        index += 1

    #last objects leaving conveyor
    last = conveyor[SIZE - 1]
    prev = conveyor[SIZE - 2]

    if last:
        if prev and abs(last.x - prev.x) < 0.1:
            front = prev
            back = last
            front.x += random.uniform(0,1)
            back.x += random.uniform(0,1)
            if front.type == "stone":
                strike_stone(front)
            else:
                fallen_potatoes.append(front)
            if back.type == "stone":
                missed_stones.append(back)
            else:
                fallen_potatoes.append(back)
            conveyor[SIZE - 2] = None
            conveyor[SIZE - 1] = None
        else:
            last.x += random.uniform(0,1)
            if last.type == "stone":
                strike_stone(last)
            else:
                fallen_potatoes.append(last)
            conveyor[SIZE - 1] = None


#outputs
print("total objects:", totalObjects)
print("potatoes generated:", potatoCount)
print("stones generated:", stoneCount)
print("stones rejected:", len(rejected_stones))
print("missed stones:", len(missed_stones))
print("potatoes dropped:", len(fallen_potatoes))
print("total recorded:", len(rejected_stones)+len(missed_stones)+len(fallen_potatoes))

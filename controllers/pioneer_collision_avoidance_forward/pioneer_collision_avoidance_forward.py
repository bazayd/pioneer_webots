"""pioneer_collision_avoidance_forward controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
from controller import Robot

MAX_SPEED = 5.24

MAX_SENSOR_NUMBER = 16

MAX_SENSOR_VALUE = 1024

MIN_DISTANCE = 1.0

WHEEL_WEIGHT_THRESHOLD = 100

DELAY = 70

#  {.wheel_weight = {150, 0}}, {.wheel_weight = {200, 0}}, {.wheel_weight = {300, 0}}, {.wheel_weight = {600, 0}},
  # {.wheel_weight = {0, 600}}, {.wheel_weight = {0, 300}}, {.wheel_weight = {0, 200}}, {.wheel_weight = {0, 150}},
  # {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},
  # {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}},   {.wheel_weight = {0, 0}}};

SENSOR_WEIGHTS = [
   (150, 0), (200,0), (300, 0), (600,0),
   (0, 600), (0, 300), (0, 200), (0, 150),
   (0,0), (0,0), (0,0), (0,0),
   (0,0), (0,0), (0,0), (0,0)
]

# Similar to C enum range of 3 states
FORWARD, LEFT, RIGHT = range(3)


# create the Robot instance.
robot = Robot()

# get the time step of the current world.
time_step = int(robot.getBasicTimeStep())

# initiliaze left and right wheel device names
# set position
left_wheel = robot.getDevice("left wheel")
right_wheel = robot.getDevice("right wheel")
left_wheel.setPosition(float('inf'))
right_wheel.setPosition(float('inf'))

# Define and initialize leds for debugging
red_leds = [robot.getDevice("red led 1"),
            robot.getDevice("red led 2"),
            robot.getDevice("red led 3")]


# Sensors list
# for i in range of 16 max sensors
# ds is sensor name (so0, so1, so2), equivalent to C's buffer string method sprintf
# enable time step and append ds to sensors list
sensors = []
for i in range(MAX_SENSOR_NUMBER):
    name = f"so{i}"
    try:
        ds = robot.getDevice(name)
        if ds is None:
            print(f"Device {name} not found!")
        else:
            ds.enable(time_step)
            sensors.append(ds)
    except Exception as e:
        print(f"Error getting {name}: {e}")


# set current state, led number, and delay value
state = FORWARD
led_number = 0
delay = 0


# loop for program time step
while robot.step(time_step) != -1:
# current wheel weight for left and right wheels
# speed set to 0
    wheel_weight_total = [0.0, 0.0]
    speed = [0.0, 0.0]

    # Sensor processing
    # values of ds, through all 16 sensors
    for i, ds in enumerate(sensors):
    # get the value of ds (current sensor value for the sensor at index i)
    # if value is 0 then speed modifier is 0
        value = ds.getValue()
        if value == 0.0:
            modifier = 0.0
        # otherwise, if obstacle is detected, use distance to calculate and see if within min distance.
        else:
            distance = 5.0 * (1.0 - (value / MAX_SENSOR_VALUE))
            modifier = 1 - (distance / MIN_DISTANCE) if distance < MIN_DISTANCE else 0.0

        # w set to sensor weight at index i
        # cumulative wheel weight of left wheel is added to current sensor weight times the speed modifiere
        # cumulative wheel weight of right wheel is added to current sensor weight times the speed modifier
        w = SENSOR_WEIGHTS[i]
        wheel_weight_total[0] += w[0] * modifier
        wheel_weight_total[1] += w[1] * modifier

    # State machine
    if state == FORWARD:
        # if wheel weight greater than 100 threshold for wheel weight, set left wheel speed greater (slowly) and right wheel backward
        #set state to left
        if wheel_weight_total[0] > WHEEL_WEIGHT_THRESHOLD:
            speed[0] = 0.7*MAX_SPEED
            speed[1] = -0.7*MAX_SPEED
            state = LEFT
         # do the opposite as before is right wheel greater than 100 threshold 
         # set state to right 
        elif wheel_weight_total[1] > WHEEL_WEIGHT_THRESHOLD:
            speed[0] = -0.7*MAX_SPEED
            speed[1] = 0.7*MAX_SPEED
            state = RIGHT
        else:
            speed = [MAX_SPEED, MAX_SPEED]

    elif state == LEFT:
    # if state is set to left check if left wheel weight greater than threshold or vice versa for right wheel
    # if so, speed increased for left and right wheel slowler or backwards.
    # Else, keep going forward 
    # This is to avoid left wheel not detecting obstacles while turning 
        if wheel_weight_total[0] > WHEEL_WEIGHT_THRESHOLD or wheel_weight_total[1] > WHEEL_WEIGHT_THRESHOLD:
            speed[0] = 0.7*MAX_SPEED
            speed[1] = -0.7*MAX_SPEED
        else:
            speed = [MAX_SPEED, MAX_SPEED]
            state = FORWARD
    
    # Same for right state (as wheels are turning right)
    elif state == RIGHT:
        if wheel_weight_total[0] > WHEEL_WEIGHT_THRESHOLD or wheel_weight_total[1] > WHEEL_WEIGHT_THRESHOLD:
            speed[0] = -0.7*MAX_SPEED
            speed[1] = 0.7*MAX_SPEED
        else:
            speed = [MAX_SPEED, MAX_SPEED]
            state = FORWARD

    # LED cycle for debugging
    delay += 1
    if delay == DELAY:
        red_leds[led_number].set(0)
        led_number = (led_number + 1) % 3
        red_leds[led_number].set(1)
        delay = 0

    # Apply speeds
    left_wheel.setVelocity(speed[0])
    right_wheel.setVelocity(speed[1])
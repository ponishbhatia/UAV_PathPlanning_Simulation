"""Every constant of the project, defined once."""

# Map (square, world units)
MAP_SIZE = 100                 # coordinates run 0..MAP_SIZE, grid step 1
START = (8.0, 50.0)            # formation centroid
GOAL = (92.0, 50.0)
OBSTACLE_CENTER = (50.0, 50.0)
OBSTACLE_RADIUS = 10.0

# Formation
LETTERS = ("A", "I", "T", "K", "W")
DEFAULT_LETTER = "A"
N_DRONES = 11
LETTER_WIDTH = 8.0
LETTER_HEIGHT = 10.0
DRONE_RADIUS = 0.5
MIN_SEPARATION = 1.5           # smallest allowed centre-to-centre distance

# Clearances
SAFETY_MARGIN = 1.0            # guaranteed gap between any drone body and the obstacle
PLAN_BUFFER = 1.0              # extra gap used only by the planners, so smoothing can cut corners

# Planners
PLANNERS = ("dijkstra", "astar", "rrtstar")
DEFAULT_PLANNER = "astar"
RRT_ITERATIONS = 3000
RRT_STEP = 6.0
RRT_GOAL_BIAS = 0.05
RRT_GAMMA = 60.0               # rewiring radius = min(gamma*sqrt(log n / n), RRT_MAX_RADIUS)
RRT_MAX_RADIUS = 12.0
RRT_SEEDS = tuple(range(20))
DEFAULT_SEED = 0

# Path post-processing
SHORTCUT_SPACING = 0.5         # resampling before line-of-sight shortcutting
SMOOTH_SPACINGS = (10.0, 8.0, 6.0, 4.0, 3.0, 2.0, 1.5, 1.0, 0.5)  # tried largest first
PATH_DS = 0.1                  # arc-length step of the final path

# Trajectory limits (rest to rest)
V_MAX = 10.0
A_MAX = 4.0                    # limit on total acceleration, sqrt(a_t^2 + (kappa v^2)^2)
ENERGY_TIME_FACTOR = 1.5       # min-energy duration T = factor * T_min
ENERGY_SWEEP = (1.0, 1.1, 1.25, 1.5, 1.75, 2.0, 2.5, 3.0)

# Animation
ANIM_FPS = 10                  # played back in real time

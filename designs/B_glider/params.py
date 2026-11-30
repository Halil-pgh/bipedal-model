"""Named key dimensions of variant B (mm)."""
KEY = "B"
NAME = "Tower Glider"
LABEL = "B GLIDER"

TRUSS_X, TRUSS_Y = 30.0, 16.0   # truss leg section (x = sagittal depth)
CHORD = 4.0                     # chord width
DIAG = 3.6                      # diagonal width
PANEL = 30.0                    # truss panel length
END_BLOCK = 36.0                # solid ends inside sockets / splice
SPLICE_LEN = 72.0
CLEARANCE_MODE = "unload"       # shuffle: rocking only unloads the swing foot
ALPHA_DEG = 8.0                 # short steps (stance-foot friction limit)
R_S = 380.0                     # flatter sagittal sole -> small hip height change
FOOT_LEN = 190.0
FOOT_W = 74.0
R0 = 1000.0
TOWER = dict(x=40.0, y=56.0, z1=620.0)
HEAD = dict(x0=-44.0, x1=44.0, yh=56.0, z0=620.0, z1=696.0)  # tall head: board far below the battery
ESTOP_Z = 590.0
BUMPER_Z = (518.0, 562.0)
BUMPER_INSERT_Z = 540.0
REG_Z = (548.0, 596.0)   # UBEC, buck on the tower front wall

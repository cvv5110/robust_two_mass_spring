from giuseppe.continuation import ContinuationHandler
from giuseppe.guess_generation import auto_guess
from giuseppe.numeric_solvers import SciPySolver
from giuseppe.problems.input import StrInputProb
import os
from giuseppe.problems.symbolic import SymDual
from giuseppe.utils import Timer
from giuseppe import SolutionSet, load_sol_set
import numpy as np

"""
    The time-optimal rest-to-rest maneuver problem of two masses connected by a spring. The first mass experiences the control force.
"""

ocp = StrInputProb()
ocp.set_independent('t')

ocp.add_state('y1', 'y2')
ocp.add_state('y2', '(k/m) * (y3 - y1) + u/m')
ocp.add_state('y3', 'y4')
ocp.add_state('y4', '(k/m) * (y1 - y3)')
ocp.add_control('u')
ocp.add_constant('m', 1.0)
ocp.add_constant('k', 1.0)
ocp.add_constant('y1_0', 0.0)
ocp.add_constant('y2_0', 0.0)
ocp.add_constant('y3_0', 0.0)
ocp.add_constant('y4_0', 0.0)
ocp.add_constant('y1_f', 1.0)
ocp.add_constant('y2_f', 0.0)
ocp.add_constant('y3_f', 1.0)
ocp.add_constant('y4_f', 0.0)

ocp.set_cost('0', '1', '0')
ocp.add_constraint('initial', 't')
ocp.add_constraint('initial', 'y1 - y1_0')
ocp.add_constraint('initial', 'y2 - y2_0')
ocp.add_constraint('initial', 'y3 - y3_0')
ocp.add_constraint('initial', 'y4 - y4_0')
ocp.add_constraint('terminal', 'y1 - y1_f')
ocp.add_constraint('terminal', 'y2 - y2_f')
ocp.add_constraint('terminal', 'y3 - y3_f')
ocp.add_constraint('terminal', 'y4 - y4_f')

# set solvers
comp_dual  = SymDual(ocp, control_method='algebraic')
num_solver = SciPySolver(comp_dual)
guess      = auto_guess(ocp)

cont = ContinuationHandler(num_solver, guess)
cont.add_linear_series(100, {'y1_f': 1.0})
cont.add_linear_series(100, {'y2_f': 0.0})
cont.add_linear_series(100, {'y3_f': 1.0})
cont.add_linear_series(100, {'y4_f': 0.0})
cont.add_linear_series(100, {'y1_f': 0.0, 'y2_f': 0.0, 'y3_f': 0.0, 'y4_f': 0.0})
sol_set = cont.run_continuation()

print()

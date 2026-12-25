# The new hit rule (plans/hit_system_plan.md, section 3). Loaded INTO the game's namespace by hit_grid.py, so it
# may use math and beetle_physics.py helpers only: it must move into the game as it is.


def beetle_hit(b1, b2, params, pack=None, surface=None):
    """One physical hit between two beetles. Called every step for every close pair; pack / surface = None: no touch.

    S0: empty on purpose. Nobody is pushed: the control run that shows what the grid reads without any hit rule."""
    return

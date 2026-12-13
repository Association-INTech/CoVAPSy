# Simulation

## Procedural map generation (`src/simulation/generation.py`)

### How it works
1. Base rectangle, then `add_turns` adds turns (validated by `track_legal`) and repeats that.
2. Green border = the generated corners and  red border = offset by `red_corner`.
3. each segment has a width in `widths`. short segments can be widened to 2 to create more complex turns.
4. Walls and turns are placed as blocks (`place`), then written to a Webots `.wbt` world + checkpoints `.json`.

### Config
`src/simulation/config.py`

```
use_generated_map=True # use generated maps with launch_train_multiprocessing.py
map_seed = None  # None: random seed, the seed is printed at launch
complexity,size = 4, 2  # compexity: higher = more turns, size: higher = basically more floor space occupied. Recommended: (4,2)
```



### Training with new maps
`scripts/launch_train_multiprocessing2.py` regenerates a map on each iteration.
`scripts/launch_train_multiprocessing.py` works but generates maps only once

# prompt -> name reported. Several wordings of one thing map to one name (pipes are missed with a single word).
PROMPTS = {w: w for w in ('person, dog, cat, robot, chair, table, couch, bed, box, bucket, bottle, backpack, cable, rope, pole, plank, '
                          'brick, rock, log, branch, stairs, door, wall, traffic cone, car, motorcycle, bicycle, cart, ball, shoe, '
                          'potted plant, grass, bush, tree').split(', ')}
PROMPTS.update({w: 'pipe' for w in ('pipe', 'metal pipe', 'plastic pipe', 'PVC pipe', 'stack of pipes', 'pipeline')})
CLASSES = list(PROMPTS)

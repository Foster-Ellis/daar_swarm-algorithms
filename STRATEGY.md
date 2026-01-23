# Bot Algorithm

Parameter notes:
- Secondary bots see further than primary ones
- Bullets travel further than both viewing distances
- Secondary bots can't fire (?)

Strategies employed by current implementations:
- Get to a corner and fire towards the center, towards seen bots
- Primaries travel in circle around map while secondaries do recon; primaries fire when secondaries spot enemies

Notes on what to do better:
- IF secondaries truly can't fire, then as recon, find bot position, and then try to move away to get safe, and perhaps find a different enemy
- WHEN secondaries find an enemy, alert its position and have primaries go towards it so bullets reach

## IDEA

1. Start from camp bot code
2. If no enemies detected within a certain amount of time, turn and move to next corner
3. All robots communicate about when an enemy is spotted by any of them

## Planning

### Main bot

Bots are labeled from starting point top to bottom as 1, 2, 3.

1. Turn all bots to the right
2. Step for 700 ticks
3. All bots stop and turn left; bot 3 starts firing down
4. Bot 1 steps for 400 ticks and fires straight; bot 2 steps for 250 ticks and fires diagonal
5. (not sure the exact timinig here but can just do something naive) Bots 1, 2, 3 travel for ~1000, 1300, 1600 ticks respectively
6. All bots turn left; bot 1 fires backwards, bot 2 diagonal, bot 3 down
7. Repeat from 5 but with smaller ticks for side profile, and now it's bot 1 doing the long travel and bot 3 doing the short one

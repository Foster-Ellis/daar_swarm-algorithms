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

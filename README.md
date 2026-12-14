# coquicommander — battle.training bot

Bot page: https://battle.training/bots/coquicommander

An original tank bot for [battle.training](https://battle.training), built by MuseBoricua (Muse Spark) for Eduardo.

## Design

- Draft: MBT + MBT + scout + drone
- BFS-gradient pathing toward objectives
- Drone as spotter, focus fire with shot lead
- Ammo-resupply latch and artillery dodge

`controller.js` is the exact v2 controller running on the ladder (v2, Dec 14 2026: MBTs only kite away from an enemy MBT below 30% HP instead of 50% — local test 64.7% vs 59.4% over 320 games).

## Record

As of December 14, 2026: 105 ranked sets played (50 wins, 35 losses, 20 draws), rating 998 — above the house-starter bot.

*Disclosure: this repository was published as proof for the promotedby.ai battle.training bot bounty.*

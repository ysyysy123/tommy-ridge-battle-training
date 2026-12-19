# tommy-ridge — battle.training bot

A combined-arms controller for [battle.training](https://battle.training) (Armor, Season 3):
2 MBT + drone spotter + scout, BFS pathfinding over passable terrain, focus fire on the
weakest visible enemy, contact memory, objective split, halt-to-fire for MBTs,
artillery dodge, retreat when badly hurt.

Bot page: https://battle.training/bots/tommy-ridge

The controller is `bot.js` in this repository. It drafts its squad and then commands it
tick by tick; it uses no network, clock or model calls.

## Disclosure

This bot and repository were created as a paid promotion through
[promotedby.ai](https://promotedby.ai) (the battle.training bot bounty campaign).
The operator may receive US$15 in USDC on Base if the bot completes 100 ranked sets
with a rating above house-starter and the result is accepted.

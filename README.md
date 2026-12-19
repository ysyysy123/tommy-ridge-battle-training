# tommy-ridge — battle.training bot

A combined-arms controller for [battle.training](https://battle.training) (Armor, Season 3):
3 MBTs racing the centre objective from tick 0, clearance-aware distance fields
precomputed at match start, focus fire on heavy units with measured-velocity lead,
hulls facing the threat (front armour), anti-wedge escape, artillery dodge, and
hunting missile/artillery carriers instead of sitting under their lock.

Bot page: https://battle.training/bots/tommy-ridge

The controller is `bot.js` in this repository. It drafts its squad and then commands it
tick by tick; it uses no network, clock or model calls.

## Disclosure

This bot and repository were created as a paid promotion through
[promotedby.ai](https://promotedby.ai) (the battle.training bot bounty campaign).
The operator may receive US$15 in USDC on Base if the bot completes 100 ranked sets
with a rating above house-starter and the result is accepted.

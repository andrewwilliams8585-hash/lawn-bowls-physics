# Lawn bowls physics

A dependency-free JavaScript simulation of a biased lawn bowl. Predict a shot on an empty rink or simulate an end with bowl-to-bowl collisions, jack movement and ditches.

## Try a 27-metre draw

Save this example as `draw.mjs` beside `physics.js`, then run `node draw.mjs` with Node.js 24.

```js
import { solveDraw } from './physics.js';

const shot = solveDraw({
  from: { x: 0, y: 2 },
  target: { x: 0, y: 29 },
  greenSpeed: 14,
  bias: -1
});

const degrees = shot.aim * 180 / Math.PI;
console.log(`Aim ${degrees.toFixed(1)}° and deliver at ${shot.speed.toFixed(2)} m/s.`);
```

The example uses a green where a 27-metre draw takes about 14 seconds. Positive angles aim right of the centre line. Negative bias curves the bowl left.

## Run the checks

```sh
node physics.test.mjs
```

The suite prints a calibration table and checks delivery paths, collisions, ditch crossings, simulation replay and timing. The model assumptions, published calibration references and known deviations from measured collisions are documented at the top of `physics.js`.

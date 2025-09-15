# Kinematics TypeScript Library

A TypeScript library for kinematics calculations including position, velocity, and projectile motion.

## Installation

```bash
npm install kinematics-ts
```

## Usage

```typescript
import { Kinematics, Vector2D } from 'kinematics-ts';

// Calculate position after time
const position = Kinematics.calculatePosition(
  { x: 0, y: 0 }, // initial position
  { x: 10, y: 5 }, // velocity
  { x: 0, y: -9.81 }, // acceleration
  2 // time in seconds
);

// Simulate projectile motion
const state = Kinematics.projectileMotion(
  { x: 0, y: 10 }, // initial position
  { x: 20, y: 0 }, // initial velocity
  9.81, // gravity
  1 // time
);
```

## Development

```bash
npm install
npm run dev    # Watch mode
npm run build  # Build for production
npm test       # Run tests
```

## License

MIT
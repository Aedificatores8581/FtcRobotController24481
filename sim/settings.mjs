// Shared by the HTML form and the server. [label, nominal, min, max, step] or choices.
export const groups = {
  Scenario: {
    under: ['Parking route', 1, ['Direct → A5', 'Under hive → A5']],
    vision: ['AprilTags', 0, ['Visible', 'Disconnected', 'Lost on return', 'CELL elevation changed']],
  },
  'Pedro & chassis': {
    limit: ['Path speed cap · %', 100, 15, 100, 1],
    headingP: ['Heading P', 5.940058687775453, .1, 14, .1],
    forward: ['Forward response · %', 100, 40, 130, 1],
    strafe: ['Strafe response · %', 100, 40, 130, 1],
    turn: ['Max yaw · °/s', 300, 90, 600, 10],
    lag: ['Motor lag · ms', 80, 10, 350, 5],
    loop: ['Loop period · ms', 10, 5, 50, 1],
  },
  'Start & odometry error': {
    startX: ['Initial X error · in', 0, -8, 8, .1],
    startY: ['Initial Y error · in', 0, -8, 8, .1],
    startH: ['Initial yaw error · °', 0, -15, 15, .5],
    driftX: ['Forward residual · in/rad', 0, -5, 5, .05],
    driftY: ['Lateral residual · in/rad', 0, -5, 5, .05],
    odo: ['Distance scale · %', 100, 90, 110, .1],
  },
  'Launch & alignment': {
    shotX: ['Far X · in', 58.8042, 48, 72, .25],
    shotY: ['Far Y · in', 128.4604, 108, 133, .25],
    spin: ['Spin-up · s', 5.5, 1, 10, .1],
    feed: ['Feed · s', 2, .5, 5, .1],
    settle: ['Settle · ms', 200, 0, 2000, 25],
    posTol: ['Position tolerance · in', 1, .1, 4, .1],
    headingTol: ['Yaw tolerance · °', 3, .25, 15, .25],
  },
  'Flower & time budget': {
    reach: ['Center to bar · in', 14, 6, 21, .25],
    stage: ['Staging Y · in', 117, 104, 127, .25],
    push: ['Push speed · in/s', 8, 2, 16, .5],
    lower: ['Lower · ms', 300, 50, 1500, 25],
    collect: ['Collect · ms', 350, 0, 1500, 25],
    raise: ['Raise · ms', 300, 50, 1500, 25],
    travel: ['Trip allowance · s', 6, 2, 12, .25],
    underReserve: ['Under-hive reserve · s', 5.5, 1, 10, .25],
    directReserve: ['Direct reserve · s', 3, 1, 10, .25],
  },
  'Alliance partner': {
    partner: ['18″ footprint', 1, ['Hidden', 'Stationary', 'Moving linearly']],
    px: ['X · in', 36, 9, 132, 1],
    py: ['Y · in', 115, 9, 132, 1],
    endX: ['End X · in', 70, 9, 132, 1],
    endY: ['End Y · in', 115, 9, 132, 1],
    enter: ['Appears · s', 22, 0, 29.9, .1],
    exit: ['Leaves · s', 30, .1, 30, .1],
  },
};
const fields = Object.assign({}, ...Object.values(groups));
export const defaults = Object.fromEntries(Object.entries(fields).map(([key, spec]) => [key, spec[1]]));

export function settings(input) {
  if (!input || typeof input !== 'object' || Array.isArray(input)) throw Error('Expected a tuning profile');
  for (const [key, value] of Object.entries(input)) {
    if (!Object.hasOwn(fields, key)) throw Error('Unknown setting');
    const [label, , range, max] = fields[key];
    const valid = Array.isArray(range) ? Number.isInteger(value) && range[value] !== undefined
      : value >= range && value <= max && (key !== 'loop' || Number.isInteger(value));
    if (!Number.isFinite(value) || !valid) throw Error(`Check ${label}`);
  }
  const result = {...defaults, ...input};
  if (result.enter >= result.exit) throw Error('Partner must leave after arrival');
  return result;
}

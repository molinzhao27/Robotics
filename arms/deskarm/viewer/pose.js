// The pitch and roll frames come from the Python CAD model. Only J6 moves locally.
import {Matrix4} from 'three';

const shift = (x=0,y=0,z=0) => new Matrix4().makeTranslation(x,y,z);

export function hinge({pivot},grip) {
  return shift(...pivot).multiply(new Matrix4().makeRotationZ(grip))
    .multiply(shift(...pivot.map(v=>-v)));
}

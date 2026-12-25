import { Color, MeshLambertMaterial } from 'three';

/** Side of a floor square in metres. The page says it in words, so a step can be read off the picture. */
export const SQUARE_M = 0.1;

/**
 * The floor: a line every 10 cm and a stronger one every metre, drawn from the place in the world and not
 * from the shape, so that ramps, steps and tiles carry on the same squares.
 */
export function floorMaterial(ground: string, line: string): MeshLambertMaterial {
  const material = new MeshLambertMaterial({ color: ground });
  material.onBeforeCompile = (shader) => {
    shader.uniforms['uLine'] = { value: new Color(line) };
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec2 vFloor;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvFloor = (modelMatrix * vec4(position, 1.0)).xy;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', `#include <common>
        varying vec2 vFloor;
        uniform vec3 uLine;
        float ruled(vec2 at, float every, float width) {
          vec2 p = at / every;
          vec2 w = fwidth(p) * width;
          vec2 near = abs(fract(p - 0.5) - 0.5);
          vec2 on = 1.0 - smoothstep(w * 0.5, w * 1.5, near);
          // far away the lines are closer than the pixels: fade out before they shimmer
          return max(on.x, on.y) * clamp(1.0 - max(w.x, w.y) * 2.0, 0.0, 1.0);
        }`)
      .replace('#include <color_fragment>', `#include <color_fragment>
        float ink = max(0.65 * ruled(vFloor, ${SQUARE_M.toFixed(3)}, 1.0), ruled(vFloor, 1.0, 1.6));
        diffuseColor.rgb = mix(diffuseColor.rgb, uLine, ink);`);
  };
  return material;
}

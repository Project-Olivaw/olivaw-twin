/** A colour of tokens.css, for what is drawn on a canvas and cannot use CSS. */
export function cssColor(name: `--${string}`): string {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

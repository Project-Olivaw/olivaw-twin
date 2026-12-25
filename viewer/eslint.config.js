import js from '@eslint/js';
import globals from 'globals';
import reactHooks from 'eslint-plugin-react-hooks';
import tseslint from 'typescript-eslint';

export default tseslint.config(
  { ignores: ['dist', 'node_modules'] },
  {
    extends: [js.configs.recommended, ...tseslint.configs.strict, ...tseslint.configs.stylistic],
    files: ['**/*.{ts,tsx}'],
    languageOptions: { ecmaVersion: 2022, globals: globals.browser },
    plugins: { 'react-hooks': reactHooks },
    rules: {
      ...reactHooks.configs.recommended.rules,
      '@typescript-eslint/no-non-null-assertion': 'error',
    },
  },
  {
    // Pure logic: no React, no 3D, no charts, so that it is tested without a browser.
    files: ['src/lib/**/*.ts'],
    rules: { 'no-restricted-imports': ['error', { paths: ['react', 'react-dom', 'three', 'uplot'] }] },
  },
);

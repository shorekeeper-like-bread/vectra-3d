import js from '@eslint/js';
import reactHooks from 'eslint-plugin-react-hooks';
import globals from 'globals';
import tseslint from 'typescript-eslint';

/** Section 1, law 1: every physics / pathfinding algorithm is implemented in this repository. */
const BANNED_PACKAGES = [
  'cannon', 'cannon-es', 'ammo.js', 'planck', 'planck-js', 'oimo', 'matter-js', 'p2-es',
  '@dimforge/*', 'rapier*', 'yuka', 'pathfinding', 'recast*', '@recast-navigation/*', 'three-pathfinding',
].map((name) => ({ group: [name], message: 'External physics / pathfinding engines are forbidden by the spec.' }));

export default tseslint.config(
  { ignores: ['dist', 'node_modules', 'artifacts', 'coverage'] },
  js.configs.recommended,
  ...tseslint.configs.recommendedTypeChecked,
  {
    languageOptions: {
      globals: { ...globals.browser },
      parserOptions: { projectService: { allowDefaultProject: ['eslint.config.js', 'scripts/*.mjs'] }, tsconfigRootDir: import.meta.dirname },
    },
    rules: {
      '@typescript-eslint/no-explicit-any': 'error',
      '@typescript-eslint/consistent-type-imports': 'error',
      '@typescript-eslint/no-unused-vars': ['error', { argsIgnorePattern: '^_', varsIgnorePattern: '^_' }],
      '@typescript-eslint/switch-exhaustiveness-check': 'error',
      'no-restricted-imports': ['error', { patterns: BANNED_PACKAGES }],
      eqeqeq: 'error',
    },
  },
  {
    // The simulation core is headless and deterministic: no renderer, no DOM, no wall clock, no Math.random.
    files: ['src/engine/{core,physics,procedural,ai}/**/*.ts', 'src/engine/{components,simulation}.ts'],
    rules: {
      'no-restricted-imports': ['error', {
        patterns: [
          ...BANNED_PACKAGES,
          { group: ['three', 'three/*', 'react', 'react-dom', 'zustand', '**/renderer/*', '**/editor/*'], message: 'The simulation core must stay headless.' },
        ],
      }],
      'no-restricted-properties': ['error',
        { object: 'Math', property: 'random', message: 'Use the seeded Rng.' },
        { object: 'Date', property: 'now', message: 'The simulation clock is the tick counter.' },
        { object: 'performance', property: 'now', message: 'Inject a clock; simulation state must not depend on wall time.' },
      ],
      'no-restricted-globals': ['error', 'window', 'document', 'navigator', 'localStorage'],
    },
  },
  {
    files: ['src/**/*.tsx', 'src/editor/**/*.ts'],
    plugins: { 'react-hooks': reactHooks },
    rules: reactHooks.configs.recommended.rules,
  },
  {
    files: ['scripts/**/*.mjs', 'eslint.config.js'],
    ...tseslint.configs.disableTypeChecked,
    languageOptions: { globals: { ...globals.node } },
  },
);

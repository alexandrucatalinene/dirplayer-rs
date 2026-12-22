// jest-dom adds custom jest matchers for asserting on DOM nodes.
// allows you to do things like:
// expect(element).toHaveTextContent(/react/i)
// learn more: https://github.com/testing-library/jest-dom
import '@testing-library/jest-dom';

Object.defineProperty(window, 'AudioContext', {
  configurable: true,
  value: jest.fn().mockImplementation(() => ({
    state: 'running',
    resume: jest.fn().mockResolvedValue(undefined),
  })),
});

jest.mock('vm-rust', () => {
  const module = {
    __esModule: true,
    default: jest.fn().mockResolvedValue(undefined),
    WebAudioBackend: jest.fn().mockImplementation(() => ({
      resume_context: jest.fn(),
    })),
  } as Record<string, unknown>;
  return new Proxy(module, {
    get(target, property: string | symbol) {
      if (typeof property !== 'string') {
        return undefined;
      }
      if (!(property in target)) {
        target[property] = jest.fn();
      }
      return target[property];
    },
  });
});

jest.mock('@uidotdev/usehooks', () => ({
  useMeasure: () => [jest.fn(), { width: 0, height: 0 }],
}));

jest.mock('flexlayout-react', () => ({
  Layout: () => null,
  Model: { fromJson: jest.fn(() => ({})) },
}));

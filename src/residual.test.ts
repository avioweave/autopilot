import { describe, expect, it } from 'vitest';
import { UnimplementedResidualCorrector } from './residual.ts';

describe('UnimplementedResidualCorrector (documented stub, not built)', () => {
  it('throws clearly rather than silently no-op-ing', () => {
    const corrector = new UnimplementedResidualCorrector();
    expect(() => corrector.correct({ mode: 'heading', baseCommand: 5, context: {} })).toThrow(
      /avioweave\/minds/,
    );
  });
});

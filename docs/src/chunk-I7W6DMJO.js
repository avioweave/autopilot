// src/residual.ts
var UnimplementedResidualCorrector = class {
  correct(_input) {
    throw new Error(
      "Residual-correction layer is a documented extension point, not implemented. It depends on avioweave/minds landing first -- see src/residual.ts."
    );
  }
};

export {
  UnimplementedResidualCorrector
};
//# sourceMappingURL=chunk-I7W6DMJO.js.map
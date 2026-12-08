export default {
  "upper-3": {
    "method": "blend70",
    "model": "final-mlp",
    "policy": {
      "commonX": 1,
      "commonY": 1,
      "relative": 1,
      "project": 0.35,
      "iterations": 1
    },
    "wallMix": 0.7
  },
  "upper-10": {
    "method": "blend35",
    "model": "final-mlp",
    "policy": {
      "commonX": 1,
      "commonY": 1,
      "relative": 1,
      "project": 0.35,
      "iterations": 1
    },
    "wallMix": 0.35
  },
  "random-3": {
    "method": "blend35",
    "model": "final-mlp",
    "policy": {
      "commonX": 1,
      "commonY": 1,
      "relative": 1,
      "project": 0.35,
      "iterations": 1
    },
    "wallMix": 0.35
  },
  "random-10": {
    "model": "temporal-gru",
    "alpha": 1,
    "wallMix": 0.35
  },
  "straight-3": {
    "method": "blend35",
    "model": "final-mlp",
    "policy": {
      "commonX": 1,
      "commonY": 1,
      "relative": 1,
      "project": 0.35,
      "iterations": 1
    },
    "wallMix": 0.35
  },
  "straight-10": {
    "method": "blend35",
    "model": "final-mlp",
    "policy": {
      "commonX": 1,
      "commonY": 1,
      "relative": 1,
      "project": 0.35,
      "iterations": 1
    },
    "wallMix": 0.35
  }
};

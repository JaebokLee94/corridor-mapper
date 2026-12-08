// Acquisition and inference have separate revisions so an older compute server cannot silently serve stale maps.
export const upperRouteRevision = 'vehicle-paths-v3';
export const previousUpperEstimatorRevision = 'upper-ranges-v3-20261207';
export const nearDirectRevision = 'upper-direct-graph-20261208';
export const upperEstimatorRevision = 'upper-ranges-spaced-20261207';
export const usesUpperRouteModel = revision =>
  revision === 'independent-paths-v1' || revision === 'vehicle-paths-v2' || revision === upperRouteRevision;

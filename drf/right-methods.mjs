// Fixed production settings. Experiment overrides are recorded in the exported protocol.
export const echoFamilyDefaults=Object.freeze({
  cnnMapStride:4,cnnResidualWeight:.5,
  pairMapStride:4,pairWarmupFrames:15,
  slamMapStride:8,slamPoseSteps:2,
});
export const rightMethods={
  gat:{name:'GAT + GPR',curves:true,description:'Jung et al. GAT on four measured snapshots, followed by DBSCAN and Gaussian process regression.'},
  wmp:{name:'WM-P',description:'Wall Mapping with Pair Tracking'},
  gbdt:{name:'EchoSpline-GBDT',curves:true,description:'Predicts wall-height corrections on the 2 m EchoSpline fit. The current version uses features from the spatial fit and its measured support.'},
  'spline-cnn':{name:'이전 EchoSpline-CNN',curves:true,deprecated:true,description:'거리 특징을 사용한 이전 모델입니다. 저장된 결과를 식별하기 위해 남겨 두며 새 계산에는 사용하지 않습니다.'},
  'spline-cnn-fast':{name:'EchoSpline-CNN',curves:true,description:'반사 후보와 벽 높이로 CNN 지도를 만듭니다. 현재 버전에서는 공간 적합과 CNN 예측의 차이를 학습한 모델로 벽 높이를 보정합니다.'},
  'pair-ridge':{name:'EchoSpline-Ridge (Computational Reduction)',curves:true,pairSelector:'ridge',description:'Ridge selects up to 10 measured pairs every 10 snapshots; EchoSpline fits a wall from the selected pairs. Frozen pair-selection model trained on 3, 5, 7 and 10 vehicles.'},
  'pair-gbdt':{name:'EchoSpline-GBDT (Computational Reduction)',curves:true,pairSelector:'gbdt',description:'GBDT selects up to 10 measured pairs every 10 snapshots; EchoSpline fits a wall from the selected pairs. Frozen pair-selection model trained on 3, 5, 7 and 10 vehicles.'},
  'pair-extra-trees':{name:'EchoSpline-ExtraTrees (Computational Reduction)',curves:true,pairSelector:'extraTrees',description:'ExtraTrees selects up to 10 measured pairs every 10 snapshots; EchoSpline fits a wall from the selected pairs. Frozen pair-selection model trained on 3, 5, 7 and 10 vehicles.'},
  'spline-slam':{name:'EchoSpline-SLAM',curves:true,description:'Estimates vehicle starts and one wall from common-axis displacements and reflected ranges. The first vehicle anchors the map. Crosses mark estimated vehicle positions.'},
  // Retain EchoArc for shared URLs and saved runs; it is hidden from the menu.
  arc:{name:'EchoArc-CNN',curves:true,description:'Upper-arc ellipse votes and a frozen CNN. Peak probability threshold 0.70.'}
};

export const activeRightMethods=Object.keys(rightMethods).filter(id=>!rightMethods[id].deprecated);

// Migrate new execution requests only; saved result IDs retain their original meaning.
export function canonicalRightMethod(id){
  return id==='spline-cnn'?'spline-cnn-fast':id==='wmf'?'wmp':id??'wmp';
}

const tensors = [
  'enc.weight',
  'enc.bias',
  'query.weight',
  'query.bias',
  'key.weight',
  'key.bias',
  'lag',
  'hidden.weight',
  'hidden.bias',
  'head.weight',
  'head.bias'
];

export function packAttention(weights) {
  const values = [],
    offset = {};
  for (const name of tensors) {
    offset[name] = values.length;
    values.push(...weights[name].flat());
  }
  return { values: Float32Array.from(values), offset };
}

// Each workgroup reads one [7 lags,15 measured features] graph and writes
// [contact angle, uncertainty]. Shared memory holds only this graph's activations.
// One frame requires a single host readback independent of the number of echoes.
export function attentionShader(o) {
  return `
@group(0) @binding(0) var<storage,read> graph: array<f32>;
@group(0) @binding(1) var<storage,read> w: array<f32>;
@group(0) @binding(2) var<storage,read_write> output: array<f32>;
var<workgroup> z: array<f32,168>;
var<workgroup> proj: array<f32,192>;
var<workgroup> logit: array<f32,7>;
var<workgroup> state: array<f32,96>;
var<workgroup> hidden: array<f32,48>;
@compute @workgroup_size(64)
fn main(@builtin(workgroup_id) id:vec3u, @builtin(local_invocation_index) lane:u32) {
  for(var i=lane;i<168u;i+=64u) {
    let t=i/24u; let c=i%24u; var v=w[${o['enc.bias']}u+c];
    for(var j=0u;j<15u;j++){v+=graph[id.x*105u+t*15u+j]*w[${o['enc.weight']}u+c*15u+j];}
    z[i]=tanh(v);
  }
  workgroupBarrier();
  for(var i=lane;i<192u;i+=64u) {
    let group=i/24u;let c=i%24u;
    let off=select(${o['key.weight']}u,${o['query.weight']}u,group==0u);
    var v=w[select(${o['key.bias']}u,${o['query.bias']}u,group==0u)+c];
    let row=select(group-1u,0u,group==0u);
    for(var j=0u;j<24u;j++){v+=z[row*24u+j]*w[off+c*24u+j];}
    proj[i]=v;
  }
  workgroupBarrier();
  if(lane<7u) {
    var v=0.0;
    for(var j=0u;j<24u;j++){v+=proj[j]*proj[(1u+lane)*24u+j];}
    logit[lane]=v*0.2041241452+w[${o.lag}u+lane];
  }
  workgroupBarrier();
  for(var i=lane;i<96u;i+=64u) {
    let c=i%24u;
    if(i<24u){state[i]=z[c];}
    else if(i<48u){
      var m=logit[0];for(var k=1u;k<7u;k++){m=max(m,logit[k]);}
      var a=0.0;var b=0.0;
      for(var k=0u;k<7u;k++){let e=exp(logit[k]-m);a+=e*z[k*24u+c];b+=e;}
      state[i]=a/b;
    }else if(i<72u){state[i]=z[72u+c];}else{state[i]=z[144u+c];}
  }
  workgroupBarrier();
  if(lane<48u){
    var v=w[${o['hidden.bias']}u+lane];
    for(var k=0u;k<96u;k++){v+=state[k]*w[${o['hidden.weight']}u+lane*96u+k];}
    hidden[lane]=v/(1.0+exp(-v));
  }
  workgroupBarrier();
  if(lane<2u){
    var v=w[${o['head.bias']}u+lane];
    for(var k=0u;k<48u;k++){v+=hidden[k]*w[${o['head.weight']}u+lane*48u+k];}
    if(lane==0u){output[id.x*2u]=2.1*tanh(v);}
    else{output[id.x*2u+1u]=0.2+max(0.0,v)+log(1.0+exp(-abs(v)));}
  }
}`;
}
export async function createAttentionGpu(weights, cpu) {
  const adapter = await globalThis.navigator?.gpu?.requestAdapter();
  if (!adapter) throw new Error('WebGPU unavailable');
  const device = await adapter.requestDevice(),
    packed = packAttention(weights);
  let closed = false,
    failed,
    resident,
    io,
    calls = 0;
  const close = () => {
    if (closed) return;
    closed = true;
    if (io) for (const b of io.buffers) b.destroy();
    resident?.destroy();
    device.destroy();
  };
  device.lost.then((info) => {
    failed = new Error(info.message || 'WebGPU device lost');
  });
  try {
    const shader = device.createShaderModule({ code: attentionShader(packed.offset) });
    const pipeline = await device.createComputePipelineAsync({
      layout: 'auto',
      compute: { module: shader, entryPoint: 'main' }
    });
    const buffer = (size, usage) => device.createBuffer({ size, usage });
    resident = buffer(packed.values.byteLength, GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST);
    device.queue.writeBuffer(resident, 0, packed.values);
    const infer = async (nodes) => {
      if (closed || failed) throw failed || new Error('Temporal GAT GPU is closed');
      const n = nodes.length / 105;
      if (!n) return new Float32Array();
      if (!Number.isInteger(n) || n > device.limits.maxComputeWorkgroupsPerDimension)
        throw new RangeError('Invalid graph batch');
      if (!io || io.capacity < n) {
        if (io) for (const b of io.buffers) b.destroy();
        const capacity = 2 ** Math.ceil(Math.log2(n));
        const input = buffer(capacity * 420, GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST);
        const output = buffer(capacity * 8, GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_SRC);
        const staging = buffer(capacity * 8, GPUBufferUsage.MAP_READ | GPUBufferUsage.COPY_DST);
        const group = device.createBindGroup({
          layout: pipeline.getBindGroupLayout(0),
          entries: [input, resident, output].map((b, binding) => ({ binding, resource: { buffer: b } }))
        });
        io = { capacity, input, output, staging, group, buffers: [input, output, staging] };
      }
      device.queue.writeBuffer(io.input, 0, nodes);
      const encoder = device.createCommandEncoder(),
        pass = encoder.beginComputePass();
      pass.setPipeline(pipeline);
      pass.setBindGroup(0, io.group);
      pass.dispatchWorkgroups(n);
      pass.end();
      encoder.copyBufferToBuffer(io.output, 0, io.staging, 0, n * 8);
      device.queue.submit([encoder.finish()]);
      await io.staging.mapAsync(GPUMapMode.READ, 0, n * 8);
      try {
        return new Float32Array(io.staging.getMappedRange(0, n * 8).slice(0));
      } finally {
        io.staging.unmap();
      }
    };
    const probe = Float32Array.from({ length: 315 }, (_, i) => Math.sin(0.13 * i)),
      actual = await infer(probe);
    for (let i = 0; i < 3; i++) {
      const ref = cpu(probe.subarray(i * 105, (i + 1) * 105));
      if (ref.some((v, k) => !Number.isFinite(actual[2 * i + k]) || Math.abs(v - actual[2 * i + k]) > 5e-4))
        throw new Error('Temporal GAT GPU calibration exceeded FP32 tolerance');
    }
    // GPUAdapterInfo itself cannot cross the comparison worker's postMessage boundary.
    const { vendor = '', architecture = '', device: id = '', description = '' } = adapter.info ?? {};
    return {
      close,
      adapterInfo: { vendor, architecture, device: id, description },
      get completedCalls() {
        return calls;
      },
      async predict(nodes) {
        const result = await infer(nodes);
        calls++;
        return result;
      }
    };
  } catch (error) {
    close();
    throw error;
  }
}

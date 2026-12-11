const api='http://127.0.0.1:9174/api/';
const point=p=>Array.isArray(p) && p.length===2 && p.every(Number.isFinite);

// Sensor packets only. Row t contains the upper triangle of unordered pairs (i<j).
// O(T*(N² + E log E)) for E echoes per frame, including per-pair sorting.
export function bankPayload(n,packets){
  const {slamAnchorStart:anchor,slamAnchorHeadingRad:heading}=packets[0];
  if(!point(anchor) || !Number.isFinite(heading) || Math.abs(heading)>Math.PI)
    throw new Error('Local Direct inference requires V1’s initial position and heading.');
  const d=[],r=[];
  for(const {t,configs,slamDirectRanges} of packets){
    if(t!==d.length+1 || configs.length!==n*(n-1)/2 || slamDirectRanges?.length!==configs.length)
      throw new Error('Local Direct inference requires each pair at every snapshot.');
    const distances=[],echoes=[];
    for(let i=1,k=0;i<n;i++)for(let j=i+1;j<=n;j++,k++){
      const pair=configs[k],direct=slamDirectRanges[k];
      if(pair.i!==i || pair.j!==j || direct.i!==i || direct.j!==j || !Number.isFinite(direct.dHat))
        throw new Error('Invalid local Direct pair or distance.');
      distances.push(direct.dHat);
      echoes.push(pair.paths.map(p=>p.dHat).filter(x=>x>0 && Number.isFinite(x)).sort((a,b)=>a-b));
    }
    d.push(distances);r.push(echoes);
  }
  return {n,anchor,heading,d,r};
}

// A null sample ends a supported run. The H200 scorer ignores isolated points.
function wallCurves(wall){
  if(!Array.isArray(wall) || wall.length!==501)throw new Error('Incomplete local Direct wall.');
  const curves=[];
  let line=[];
  for(const p of wall){
    if(p===null){
      if(line.length>1)curves.push(line);
      line=[];
    }else if(point(p))line.push(p);
    else throw new Error('Invalid local Direct wall coordinate.');
  }
  if(line.length>1)curves.push(line);
  return curves;
}

// The companion evaluates a causal sequence in one batch. Step requests only its
// own prefix. Never show the endpoint wall on an earlier playback frame.
export function directBankClient(n,prefix,send=fetch,predict=false){
  const endpoint=api+(predict?'direct-predict':'direct-bank');
  const model=predict?'Direct-Predict':'Direct-H33';
  const name=predict?'Direct Predict':'Direct Bank C';
  const controller=new AbortController();
  let positions=[],curves,anchor,backend;
  return {
    close(){controller.abort();},
    async step({t},limit){
      let ms=0;
      if(t>positions.length){
        const start=performance.now(),body=bankPayload(n,prefix(limit));
        const response=await send(endpoint,{method:'POST',headers:{'Content-Type':'application/json'},
          credentials:'omit',redirect:'error',body:JSON.stringify(body),signal:controller.signal})
          .catch(()=>{throw new Error('Start the EchoMap server on port 9174 and allow local access, or select Direct Ranges.');});
        if(!response.ok){
          const failure=await response.json().catch(()=>null);
          throw new Error(failure?.error || name+' returned HTTP '+response.status+'. Check the local EchoMap server and retry.');
        }
        const result=await response.json();
        if(result.model!==model || (predict && result.revision!=='measurement-history-5') || !['cpu','cuda'].includes(result.device))
          throw new Error('This EchoMap server does not provide '+name+(predict?' (measurement-history-5)':'')+'. Update the local server and retry.');
        backend=result.device==='cuda'?'H200':'Local CPU';
        if(!Array.isArray(result.positions) || result.positions.length!==limit ||
          !result.positions.every(row=>Array.isArray(row) && row.length===n && row.every(point)))
          throw new Error('Invalid local Direct vehicle positions.');
        positions=result.positions;curves=wallCurves(result.wall);anchor=body.anchor;
        ms=performance.now()-start;
      }
      const mapUpdated=t===positions.length;
      return {t,estimatedPoses:positions[t-1],anchorWorld:anchor,posePopulation:'all',candidates:[],
        mapUpdated,curves:mapUpdated?curves:[],ms,backend};
    }
  };
}

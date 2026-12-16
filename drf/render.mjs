import { recordedMethodName } from './right-methods.mjs?v=20261207-short-gaps';
import {confirmedExtensions} from './checked-centre.mjs?v=20261112-chain-tips';
import { centreSpline } from './centre-spline.mjs';
import { wallXRange, clipWallPath } from './wall-extent.mjs';
import { centreMetricNames, interpolationResult, interpolationPair } from './interpolation-panel.mjs?v=20261214-drive';
import { boundsOf } from "../legacy/surf/map.mjs";
import { drawTex, measureTex, prepareCanvasMath } from "./latex.mjs";

// Display affine transform only: each axis retains metres; inference never sees pixels.
export const mapToScreen=(p,c,b)=>[b.x+b.w/2+(p[0]-c.cx)*c.scaleX,b.y+b.h/2-(p[1]-c.cy)*c.scaleY];
export const mapToWorld=(p,c,b)=>[c.cx+(p[0]-b.x-b.w/2)/c.scaleX,c.cy-(p[1]-b.y-b.h/2)/c.scaleY];
export function zoomMap(c,factor,anchor,box) {
  const p=mapToWorld(anchor,c,box),scaleX=Math.max(.05,Math.min(100000,c.scaleX*factor)),scaleY=Math.max(.05,Math.min(100000,c.scaleY*factor));
  return {cx:p[0]-(anchor[0]-box.x-box.w/2)/scaleX,cy:p[1]+(anchor[1]-box.y-box.h/2)/scaleY,scaleX,scaleY};
}

const UI_FONT='-apple-system, BlinkMacSystemFont, "Pretendard", "Noto Sans KR", "Apple SD Gothic Neo", Arial, sans-serif';
const uiFont=(size,weight=400) => `${weight} ${size}px ${UI_FONT}`;

// Prose uses the UI font; every $...$ expression is compiled from LaTeX to SVG.
// One baseline and the SVG metrics align accents, fractions, and scripts correctly.
function drawRich(ctx,text,x,y,{size=14,weight=400,align='left',color}={}) {
  ctx.save();ctx.font=uiFont(size,weight);ctx.textAlign='left';
  if (color) ctx.fillStyle=color;
  const mathSize=size*1.08;
  const runs=text.split('$').map((part,k)=>({text:part,math:k%2===1,
    width:k%2===1 ? measureTex(part,mathSize).width : ctx.measureText(part).width}));
  const width=runs.reduce((sum,run)=>sum+run.width,0);
  let cursor=align==='center' ? x-width/2 : align==='right' ? x-width : x;
  for (const run of runs) {
    if (run.math) drawTex(ctx,run.text,cursor,y,{size:mathSize,weight,color:ctx.fillStyle});
    else ctx.fillText(run.text,cursor,y);
    cursor+=run.width;
  }
  ctx.restore();
  return width;
}

function drawGrid(ctx,box,xs,ys,color) {
  ctx.save();ctx.strokeStyle=color;ctx.lineWidth=1;ctx.setLineDash([]);ctx.beginPath();
  for (const x of xs) if (x>box.x+1 && x<box.x+box.w-1) {ctx.moveTo(x,box.y);ctx.lineTo(x,box.y+box.h);}
  for (const y of ys) if (y>box.y+1 && y<box.y+box.h-1) {ctx.moveTo(box.x,y);ctx.lineTo(box.x+box.w,y);}
  ctx.stroke();ctx.restore();
}

function metreTicks(min,max) {
  const first=Math.ceil(min/10);
  return Array.from({length:Math.max(0,Math.floor(max/10)-first+1)},(_,i)=>(first+i)*10);
}

// Light-mode palettes are preserved byte for byte. Palette selection affects drawing only.
const palettes = {
  Dbar: [[255,255,255],[255,225,143],[255,172,66],[239,100,29],[184,41,20]],
  betaHat: [[255,255,255],[214,233,249],[145,195,229],[61,142,196],[8,81,156]],
};
const darkPalettes = {
  Dbar: [[22,38,48],[96,62,37],[161,88,35],[221,130,46],[255,206,122]],
  betaHat: [[22,38,48],[27,72,102],[34,112,155],[72,163,203],[152,219,242]],
};
function fieldPalette(field='Dbar') {
  const root=document.documentElement,background=getComputedStyle(root).getPropertyValue('--color-plot-bg').trim();
  const hex=background.match(/^#([a-f\d]{3}|[a-f\d]{6})$/i);
  const channels=hex ? (hex[1].length===3 ? [...hex[1]].map(c=>parseInt(c+c,16)) : hex[1].match(/../g).map(c=>parseInt(c,16)))
    : background.match(/^rgba?\(\s*([\d.]+)[, ]+([\d.]+)[, ]+([\d.]+)/)?.slice(1).map(Number);
  const explicit=root.dataset?.theme;
  // The actual plot background takes precedence over the system preference when
  // no explicit theme is selected. A system event cannot override explicit light.
  const dark=explicit==='dark' || (explicit!=='light' && (channels
    ? .2126*channels[0]+.7152*channels[1]+.0722*channels[2]<128
    : matchMedia('(prefers-color-scheme: dark)').matches));
  const key=field in palettes ? field : 'Dbar';
  const colors=dark ? [channels ?? darkPalettes[key][0],...darkPalettes[key].slice(1)] : palettes[key];
  return {key:`${dark ? 'dark' : 'light'}:${key}:${colors[0].join(',')}`,colors};
}
function writeHeatPixel(pixels, offset, t, palette) {
  const p = Math.max(0,Math.min(1,t)) * (palette.length-1), i = Math.min(palette.length-2,Math.floor(p));
  const low = palette[i], high = palette[i+1], fraction = p-i;
  for (let k=0;k<3;k++) pixels[offset+k] = Math.round(low[k]+(high[k]-low[k])*fraction);
  pixels[offset+3] = 255;
}
const rgb = (c) => `rgb(${c.join(",")})`;
const numberLabel = (x) => !Number.isFinite(x) ? "—" : x !== 0 && (Math.abs(x) < .001 || Math.abs(x) >= 1e4) ? x.toExponential(1) : Number(x.toPrecision(3)).toString();

function plotContext(canvas,width,height,ratio) {
  const pixelsX=Math.round(width*ratio),pixelsY=Math.round(height*ratio);
  if (canvas.width!==pixelsX) canvas.width=pixelsX;
  if (canvas.height!==pixelsY) canvas.height=pixelsY;
  const ctx=canvas.getContext("2d");
  ctx.setTransform(ratio,0,0,ratio,0,0);
  ctx.clearRect(0,0,width,height);
  return ctx;
}

// Each immutable measured snapshot is shared by the wall and field views.
// A track uses the first recorded position for each vehicle in that snapshot.
const trackPositions = new WeakMap();
function measuredTrackPositions(snapshot) {
  let positions = trackPositions.get(snapshot);
  if (!positions) {
    positions = new Map();
    for (const config of snapshot.configs ?? []) {
      if (!positions.has(config.i)) positions.set(config.i, config.pHat_i);
      if (!positions.has(config.j)) positions.set(config.j, config.pHat_j);
    }
    trackPositions.set(snapshot, positions);
  }
  return positions;
}

/** Presentation only. Input field is iy*nx+ix with y ascending; canvas y is inverted.
 * O(nx*ny + history pairs + displayed paths) per field update; O(nx*ny) heatmap memory.
 * Scene geometry sets display bounds; truth overlays are optional and never sent to field.
 */
export class DrfMap {
  constructor(canvas, onInspect) {
    this.canvas = canvas;
    this.onInspect = onInspect;
    this.state = {};
    this.auto = true;
    this.camera = null;
    this.defaultScale = null;
    this.pending = null;
    this.pointer = null;
    this.heat = document.createElement("canvas");
    this.maxValue = 0;
    const resize=new ResizeObserver(() => { if (this.auto) this.camera = null; this.draw(); });
    resize.observe(canvas);
    const dashboard=canvas.closest?.('.map-panel')?.parentElement;
    if (dashboard) resize.observe(dashboard);
    const refreshTheme=()=>{
      const palette=fieldPalette(this.state.heatField);
      if (palette.key!==this.paletteKey) this.buildHeat(palette);
      this.draw();
    };
    new MutationObserver(refreshTheme).observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });
    matchMedia("(prefers-color-scheme: dark)").addEventListener("change", refreshTheme);
    canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      // At the limiting axis, another zoom-out restores the view; simulation state is untouched.
      const atFloor=this.camera && this.defaultScale && Math.max(this.defaultScale.scaleX/this.camera.scaleX,this.defaultScale.scaleY/this.camera.scaleY)>=1-1e-12;
      if (e.deltaY>0 && atFloor) this.fit();
      else this.zoom(Math.exp(-e.deltaY*.001),[e.offsetX,e.offsetY]);
    }, { passive:false });
    canvas.addEventListener("pointerdown", (e) => { if (e.button !== 0) return; canvas.setPointerCapture(e.pointerId); this.pointer = [e.clientX,e.clientY]; });
    canvas.addEventListener("pointermove", (e) => {
      if (!this.camera || !this.box) return;
      if (this.pointer) {
        this.camera.cx -= (e.clientX-this.pointer[0])/this.camera.scaleX;
        this.camera.cy += (e.clientY-this.pointer[1])/this.camera.scaleY;
        this.pointer = [e.clientX,e.clientY]; this.auto = false; this.draw(); this.onCameraChange?.();
      }
      const [x,y] = mapToWorld([e.offsetX,e.offsetY],this.camera,this.box);
      const field=this.state.mode==='geometry' ? undefined : this.state.frame;
      this.onInspect?.({x,y,grid:this.state.grid,field},this.state.frame?.t);
    });
    for (const name of ["pointerup","pointercancel","lostpointercapture"]) canvas.addEventListener(name,() => { this.pointer=null; });
  }
  set(state, paintNow = false) {
    if (state.mode==='geometry') state={...state,aspectMode:state.fillPanel?'fill':'equal'};
    const previous=this.state;
    this.state=state;
    if (state.aspectMode !== previous.aspectMode) {this.auto=true;this.camera=null;}
    // Worker and server messages clone the same physical scene into fresh arrays.
    // A new scene resets all camera modes; another frame of this scene keeps them.
    if (state.sceneKey !== previous.sceneKey) {
      this.fitBounds=null;this.fullDomain=false;this.auto=true;this.camera=null;
    } else if (state.sceneKey == null && (state.grid !== previous.grid || state.walls !== previous.walls)) {
      this.fitBounds=null;
      if (this.auto) this.camera=null;
    }
    if (state.frame !== previous.frame || state.grid !== previous.grid || state.heatField !== previous.heatField || state.scaleMode !== previous.scaleMode) this.buildHeat();
    this.draw(paintNow);
  }
  buildHeat(palette=fieldPalette(this.state.heatField)) {
    this.paletteKey=palette.key;this.heatPalette=palette.colors;
    if(this.state.mode==='geometry')return;
    const {frame,heatField="Dbar",scaleMode="linear"}=this.state, g=frame?.grid ?? this.state.grid;
    if (!g) {this.heat.width=1;this.heat.height=1;this.heatImage=null;this.maxValue=0;return;}
    const ctx=this.heat.getContext("2d");
    if (!this.heatImage || this.heat.width!==g.nx || this.heat.height!==g.ny) {
      if (this.heat.width!==g.nx) this.heat.width=g.nx;
      if (this.heat.height!==g.ny) this.heat.height=g.ny;
      this.heatImage=ctx.createImageData(g.nx,g.ny);
    }
    const data=this.heatImage, pixels=data.data, values=frame?.[heatField];
    // Replicate one native-order RGBA word so even transparent cells retain the exact palette RGB.
    const background=Uint8ClampedArray.of(...palette.colors[0].map(Math.round),0);
    new Uint32Array(pixels.buffer,pixels.byteOffset,pixels.length/4).fill(new Uint32Array(background.buffer)[0]);
    this.maxValue=0;
    if (values) for (let i=0;i<values.length;i++) {
      const v=values[i];
      if (v>this.maxValue && Number.isFinite(v)) this.maxValue=v;
    }
    if (this.maxValue>0) {
      const log=scaleMode==="log", denominator=log ? Math.log1p(this.maxValue) : this.maxValue;
      // Image rows run downwards, while measured y coordinates run upwards.
      for (let iy=0;iy<g.ny;iy++) {
        const src=iy*g.nx, dest=(g.ny-1-iy)*g.nx;
        for (let ix=0;ix<g.nx;ix++) {
          const value=values[src+ix];
          if (value>0 && Number.isFinite(value))
            writeHeatPixel(pixels,4*(dest+ix),(log ? Math.log1p(value) : value)/denominator,this.heatPalette);
        }
      }
    }
    ctx.putImageData(data,0,0);
  }
  fit(fullDomain=false) {
    // Capture the visible tracks only on an explicit fit, so later frames keep the same axes.
    this.fitBounds=fullDomain ? this.state.slamBounds?.slice() : null;
    this.fullDomain=fullDomain;this.auto=true;this.camera=null;this.draw();this.onCameraChange?.();
  }
  zoom(factor,anchor) {
    if (!this.camera || !this.box || !this.defaultScale) return;
    factor=Math.max(factor,this.defaultScale.scaleX/this.camera.scaleX,this.defaultScale.scaleY/this.camera.scaleY);
    if (factor===1) return;
    this.camera=zoomMap(this.camera,factor,anchor ?? [this.box.x+this.box.w/2,this.box.y+this.box.h/2],this.box);
    this.auto=false; this.draw();this.onCameraChange?.();
  }
  draw(paintNow = false) {
    if (paintNow) {
      // Live and replay updates already run in an animation frame.
      if (this.pending !== null) cancelAnimationFrame(this.pending);
      this.pending = null;
      this.paint(this.canvas, window.devicePixelRatio || 1);
    } else if (this.pending === null) {
      this.pending = requestAnimationFrame(() => {
        this.pending = null;
        this.paint(this.canvas, window.devicePixelRatio || 1);
      });
    }
  }
  paint(target,ratio) {
    const width=this.canvas.clientWidth,height=this.canvas.clientHeight;
    if (width<1 || height<1) return;
    // Also refresh synchronously for export or a draw before the theme observer fires.
    const palette=fieldPalette(this.state.heatField);
    if (palette.key!==this.paletteKey) this.buildHeat(palette);
    const ctx=plotContext(target,width,height,ratio), css=getComputedStyle(document.documentElement), token=(name,fallback) => css.getPropertyValue(`--color-${name}`).trim() || fallback;
    const ink=token("ink"),muted=token("ink-muted"),line=token("line"),evalColor=token("eval"),reflectionColor=token("reflection"),background=token("plot-bg");
    const wallColor=token(this.state.secondary ? 'baseline' : 'accent');
    const trackColor=token("track",muted),ellipseColor=token("ellipse",muted),truthColor=token("truth",ink);
    ctx.fillStyle=background; ctx.fillRect(0,0,width,height);
    ctx.font=uiFont(14);
    // Geometry maps need room for signed tick labels and the rotated y title.
    const geometry=this.state.mode === "geometry",left=geometry ? 68 : 52,right=geometry ? 16 : 64;
    const box={x:left,y:16,w:Math.max(1,width-left-right),h:Math.max(1,height-62)},g=this.state.grid;
    const domain=g?.domain ?? this.state.domain ?? (g ? [g.xmin,g.xmax,g.ymin,g.ymax] : [0,60,0,30]);
    // Static scene bounds keep all spatial views fixed as vehicles leave the visible map.
    // Wall candidates and measured poses affect overlays only, never the camera or inference.
    const xRange=geometry && (this.fitBounds?.slice(0,2)??this.state.xRange);
    const wallPoints=this.state.walls?.flat(),cameraBounds=this.fitBounds??this.state.cameraBounds;
    const bounds=(!this.fullDomain || xRange) && cameraBounds
      ? {xmin:cameraBounds[0],xmax:cameraBounds[1],ymin:cameraBounds[2],ymax:cameraBounds[3]}
      : (!this.fullDomain || xRange) && wallPoints?.length ? boundsOf(wallPoints) : {xmin:domain[0],xmax:domain[1],ymin:domain[2],ymax:domain[3]};
    // The heatmap grid still covers the physical scene; let tracks extend past its edges.
    if (!geometry && this.state.xRange) {
      bounds.xmin=Math.min(bounds.xmin,this.state.xRange[0]);
      bounds.xmax=Math.max(bounds.xmax,this.state.xRange[1]);
    }
    // CSS pixels/metre: every viewport and visible-range change updates the zoom floor.
    const preferredYSpan=!this.fullDomain && this.state.preferredYSpan;
    // A 4.5 px vehicle marker and its 2 px ring need room even in a shallow field.
    const inset=!geometry && cameraBounds && !this.fullDomain ? Math.min(8,box.h/6) : 0;
    const sceneYSpan=Math.max(1,bounds.ymax-bounds.ymin)*Math.max(1.04,box.h/(box.h-2*inset));
    const ySpan=Math.max(preferredYSpan || 0,sceneYSpan);
    let scaleX=box.w/(Math.max(1,bounds.xmax-bounds.xmin)*1.04),scaleY=box.h/ySpan;
    if (this.state.aspectMode==='equal') scaleX=scaleY=Math.min(scaleX,scaleY);
    if (xRange) {
      const span=xRange[1]-xRange[0];
      const targetWidth=Math.min(box.w,this.state.comparePlotWidth ?? box.w);
      if (this.state.comparePlotWidth && target===this.canvas) {
        // Let the card request its natural height even when the dashboard gives it less space.
        const canvasHeight=Math.ceil(targetWidth*ySpan/span)+62;
        if (canvasHeight!==this.compareCanvasHeight) {
          this.compareCanvasHeight=canvasHeight;
          this.canvas.style.setProperty?.('--compare-canvas-height',canvasHeight+'px');
        }
      }
      if (this.state.fillPanel) {
        // Fill panel uses independent scales for the shared wall and vehicle extents.
        scaleX=box.w/span;
      } else {
        // Equal-scale comparisons give up extra vertical margin before reducing the width.
        const minimumYSpan=this.state.comparePlotWidth ? sceneYSpan : ySpan;
        const w=Math.min(targetWidth,box.h/minimumYSpan*span);
        box.x+=(box.w-w)/2;box.w=w;scaleX=scaleY=w/span;
        if(preferredYSpan)box.h=Math.min(box.h,ySpan*scaleY);
      }
    }
    this.defaultScale={scaleX,scaleY};
    if (!this.camera) {
      this.camera={cx:xRange ? (xRange[0]+xRange[1])/2 : (bounds.xmin+bounds.xmax)/2,cy:(bounds.ymin+bounds.ymax)/2,scaleX,scaleY};
    } else {
      const factor=Math.max(1,scaleX/this.camera.scaleX,scaleY/this.camera.scaleY);
      if (factor>1) this.camera=zoomMap(this.camera,factor,[box.x+box.w/2,box.y+box.h/2],box);
    }
    const c=this.camera,screen=(p) => mapToScreen(p,c,box),lo=mapToWorld([box.x,box.y+box.h],c,box),hi=mapToWorld([box.x+box.w,box.y],c,box);
    // Fixed world grid: zoom changes its pixel spacing, never its 10 m interval.
    const xs=metreTicks(lo[0],hi[0]),ys=metreTicks(lo[1],hi[1]);
    if (target===this.canvas) {
      // Align the heading with the plotted frame in a single-map view.
      if(geometry)this.canvas.closest?.('.map-pane')?.style?.setProperty?.('--plot-right-inset',(width-box.x-box.w)+'px');
      this.box=box;
      this.canvas.dataset.view=JSON.stringify({xmin:lo[0],xmax:hi[0],ymin:lo[1],ymax:hi[1],pixelsPerMetreX:c.scaleX,pixelsPerMetreY:c.scaleY,aspectMode:this.state.aspectMode ?? 'fill',plotWidth:box.w,plotHeight:box.h,auto:this.auto});
      this.canvas.dataset.snapshot=String(this.state.frame?.t??0);
      const bounds=[lo[0],hi[0],lo[1],hi[1]];
      if (bounds.some((value,i)=>value!==this.visibleBounds?.[i])) {
        this.visibleBounds=bounds;
        this.onViewBoundsChange?.();
      }
    }
    ctx.save();ctx.beginPath();ctx.rect(box.x,box.y,box.w,box.h);ctx.clip();
    if (g && this.state.frame && !geometry) {
      const [xmin,xmax,ymin,ymax]=this.state.frame.grid?.domain ?? domain;
      const p=screen([xmin,ymax]),q=screen([xmax,ymin]);
      ctx.imageSmoothingEnabled=false; ctx.drawImage(this.heat,p[0],p[1],q[0]-p[0],q[1]-p[1]);
    }
    drawGrid(ctx,box,xs.map(x=>screen([x,0])[0]),ys.map(y=>screen([0,y])[1]),token('grid'));
    const path=(points,color,width=2,dash=[],alpha=1,cap=dash.length ? 'butt' : 'round') => {
      if (!points?.length) return;
      ctx.beginPath();ctx.globalAlpha=alpha;ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.lineJoin='round';ctx.lineCap=cap;
      points.forEach((p,i) => { const [x,y]=screen(p); i===0 ? ctx.moveTo(x,y) : ctx.lineTo(x,y); });ctx.stroke();ctx.setLineDash([]);ctx.globalAlpha=1;
    };
    // One arc per marker; a surface-coloured ring keeps overlapping markers legible.
    const marker=(p,{r=4,fill,stroke,ring=0,ringColor=background,lineWidth=2}) => {
      if (!p) return;
      const point=screen(p),[x,y]=point;ctx.beginPath();ctx.arc(x,y,r,0,Math.PI*2);
      if (fill) { if (ring) { ctx.lineWidth=ring*2;ctx.strokeStyle=ringColor;ctx.stroke(); } ctx.fillStyle=fill;ctx.fill(); }
      if (stroke) { ctx.lineWidth=lineWidth;ctx.strokeStyle=stroke;ctx.stroke(); }
      return point;
    };
    const square=(p,size,color,lineWidth=1.5) => { if (!p) return; const [x,y]=screen(p);ctx.beginPath();ctx.rect(x-size/2,y-size/2,size,size);ctx.fillStyle=background;ctx.fill();ctx.lineWidth=lineWidth;ctx.strokeStyle=color;ctx.stroke(); };
    const {layers={},wire,truth,walls=[],wallRange=wallXRange(this.state),proxy=[],candidates=[],observed=[],history=[]}=this.state;
    const insideWallRange=p=>!wallRange || (p[0]>=wallRange[0] && p[0]<=wallRange[1]);
    // Truth and other overlays stay behind the supported patches. Each patch is
    // a separate path: do not join candidates or snap their geometry to truth.
    const useCentres=layers.showProxy && ['centre','checked'].includes(this.state.interpolation);
    if(useCentres && (this.centreCandidates!==candidates || this.centreEvidence!==this.state.bridges || this.centreKind!==this.state.interpolation)) {
      this.centreCandidates=candidates; this.centreEvidence=this.state.bridges;
      this.centreKind=this.state.interpolation;
      const extensions=this.centreKind==='checked'?confirmedExtensions(this.centreEvidence??[],[]):[];
      this.centreGeometry=centreSpline(candidates,this.centreEvidence,extensions);
    }
    const supportedPatches=layers.showProxy && this.state.curves ? [...this.state.curves] : useCentres?[...this.centreGeometry.ends]:[];
    // Drawing budget only: the estimator still receives every measured path.
    const ellipseTotal=(wire?.configs ?? []).reduce((sum,config)=>sum+(config.paths?.length ?? 0),0),ellipseStride=Math.max(1,Math.ceil(ellipseTotal/600));
    let ellipseIndex=0,ellipseShown=0;
    if (layers.showEllipses) {
      // Stroke the union once: overlapping ranges must not accumulate opacity.
      // Keep each ellipse a separate subpath behind walls, candidates and vehicles.
      ctx.beginPath();ctx.globalAlpha=.28;ctx.strokeStyle=ellipseColor;ctx.lineWidth=.75;
      ctx.setLineDash([]);ctx.lineJoin='round';ctx.lineCap='round';
      const origin=screen([0,0]);
      ctx.save();
      ctx.transform(c.scaleX,0,0,-c.scaleY,origin[0],origin[1]);
      for (const config of wire?.configs ?? []) {
        const useEstimated=geometry && this.state.inferredEllipseFoci;
        const estimates=this.state.slamOverlay?.estimated;
        const a=useEstimated?estimates?.[config.i-1]:config.pHat_i;
        const b=useEstimated?estimates?.[config.j-1]:config.pHat_j;
        if(!a || !b)continue;
        const dx=b[0]-a[0],dy=b[1]-a[1],distance=Math.hypot(dx,dy),angle=Math.atan2(dy,dx),cos=Math.cos(angle),sin=Math.sin(angle);
        const cx=(a[0]+b[0])/2,cy=(a[1]+b[1])/2;
        for (const q of config.paths) {
          if (ellipseIndex++%ellipseStride!==0 || !(q.dHat>distance)) continue;
          const major=q.dHat/2,minor=Math.sqrt(major*major-distance*distance/4);
          ctx.moveTo(cx+major*cos,cy+major*sin);
          ctx.ellipse(cx,cy,major,minor,angle,0,2*Math.PI);
          ellipseShown++;
        }
      }
      ctx.restore(); // Stroke the transformed paths at their original CSS-pixel width.
      ctx.stroke();ctx.globalAlpha=1;
    }
    if (target===this.canvas && geometry) {
      this.canvas.dataset.ellipseTotal=String(ellipseTotal);this.canvas.dataset.ellipseShown=String(ellipseShown);
    }
    if (layers.showTruth) for (const wall of walls) path(wall,truthColor,geometry ? 1.75 : 2,[7,5]);
    if (layers.showObserved) for (const p of observed) square(p,9,evalColor);
    if (layers.showProxy) {
      for (const p of proxy) if(insideWallRange(p)) marker(p,{r:2.75,fill:wallColor,ring:1.25});
      for (const c of candidates) {
        if (c.status==='supported') {
          if(useCentres)continue;
          const points=[],tx=Math.cos(c.phi),ty=Math.sin(c.phi);
          for (let k=0;k<=20;k++) { const u=-c.ell+2*c.ell*k/20,b=.5*c.kappa*u*u*c.sg;
            points.push([c.center[0]+u*tx-b*ty,c.center[1]+u*ty+b*tx]); }
          supportedPatches.push(points);
        } else if (layers.showDecisions && insideWallRange(c.center)) {
          if (c.status==='pending') marker(c.center,{r:2.5,stroke:muted,lineWidth:1.25});
          else { const [x,y]=screen(c.center);ctx.beginPath();ctx.strokeStyle=muted;ctx.lineWidth=1.25;ctx.moveTo(x-2,y-2);ctx.lineTo(x+2,y+2);ctx.moveTo(x-2,y+2);ctx.lineTo(x+2,y-2);ctx.stroke(); }
        }
      }
    }
    if (layers.showSpecular || layers.showDiffuse) for (const config of truth?.configs ?? []) {
      if (layers.showSpecular) for (const q of config.specular ?? []) marker(q.s,{r:4.5,stroke:reflectionColor,lineWidth:1.75});
      if (layers.showDiffuse) for (const q of config.diffuse ?? []) marker(q.s,{r:2.25,fill:reflectionColor});
    }
    const vehicleLabels=(entries,points)=>{
      const labels=[];
      // A short label near the last vehicle can otherwise hide a wall endpoint.
      const tips=geometry ? supportedPatches.flatMap(line=>line.length?[screen(line[0]),screen(line.at(-1))]:[]) : [];
      ctx.font=uiFont(14,600);
      for (const [text,[x,y],color] of entries) {
        if (x<box.x || x>box.x+box.w || y<box.y || y>box.y+box.h) continue;
        const tw=ctx.measureText(text).width;
        // Keep leaders local when several vehicles reach the edge of the plot together.
        const side=tw/2+16,candidates=[[x,y-15],[x,y+27],[x-side,y+6],[x+side,y+6],
          [x-side,y-21],[x-side,y+33],[x+side,y-21],[x+side,y+33]];
        const position=candidates.find(([lx,ly])=> {
          const left=lx-tw/2-6,right=lx+tw/2+6,top=ly-18,bottom=ly+6;
          return left>=box.x+2 && right<=box.x+box.w-2 && top>=box.y+2 && bottom<=box.y+box.h-2
            && !labels.some(a=>left<a.right+3 && right>a.left-3 && top<a.bottom+3 && bottom>a.top-3)
            && !tips.some(([u,v])=>left<u+4 && right>u-4 && top<v+4 && bottom>v-4)
            && !points.some(([, [vx,vy]])=>left<vx+7 && right>vx-7 && top<vy+7 && bottom>vy-7);
        });
        // Keep every vehicle dot/track; omit only a number that has no room in the plot.
        if (!position) continue;
        const [lx,ly]=position,left=lx-tw/2-6;
        labels.push({left,right:lx+tw/2+6,top:ly-18,bottom:ly+6});
        if (lx!==x || ly!==y-15) { ctx.beginPath();ctx.strokeStyle=muted;ctx.lineWidth=1;ctx.moveTo(x,y);ctx.lineTo(Math.max(left,Math.min(lx+tw/2+6,x)),ly-6);ctx.stroke(); }
        ctx.beginPath();ctx.roundRect?.(left,ly-18,tw+12,24,7);ctx.globalAlpha=.75;ctx.fillStyle=background;ctx.fill();ctx.globalAlpha=1;
        ctx.lineWidth=1;ctx.strokeStyle=line;ctx.stroke();
        ctx.textAlign="center";ctx.fillStyle=color??ink;ctx.fillText(text,lx,ly);
      }
    };
    const slam=geometry && this.state.slamOverlay;
    const aps=geometry ? this.state.fixedAPs : null;
    if (layers.showVehicles && !slam && !aps?.length) {
      const tracks=new Map();
      for (const snapshot of history) {
        if (snapshot.t > (this.state.frame?.t ?? 0)) continue;
        for (const [id,p] of measuredTrackPositions(snapshot)) {
          if (!tracks.has(id)) tracks.set(id,[]);
          tracks.get(id).push(p);
        }
      }
      const current=new Map();
      for (const config of wire?.configs ?? []) { current.set(config.i,config.pHat_i);current.set(config.j,config.pHat_j); }
      // A casing separates tracks from ellipses and heat cells.
      const color=geometry ? trackColor : token("field-track",ink),casing=geometry ? background : token("field-casing",background);
      for (const points of tracks.values()) {
        path(points,casing,4.5,[],.7);path(points,color,1.75,[],geometry ? .8 : 1);
        if (points.length>1) square(points[0],geometry ? 7 : 6,color);
      }
      const positions=[...current].map(([id,p])=>[id,marker(p,{r:geometry ? 5.5 : 4.5,fill:color,ring:2,ringColor:casing})]);
      vehicleLabels(positions.map(([id,p])=>['V'+id,p]),positions);
    }
    // Paint every casing first so overlapping patch casings cannot erase earlier
    // support. Flat caps preserve endpoint gaps instead of extending each line.
    if (layers.showProxy && this.state.interpolation !== 'off') for (const bridge of (useCentres ? this.centreGeometry.links : this.state.bridges) ?? []) {
      const points = this.state.interpolation === 'hermite' ? bridge.curve : bridge.points;
      for (const piece of clipWallPath(points ?? [],wallRange)) {
        path(piece, background, 5.5, [], 1, 'butt');
        path(piece, wallColor, 3.5, [3.5, 2.5], 1, 'butt');
      }
    }
    if (layers.showProxy) for (const link of this.state.interpolatedCurves ?? []) {
      for (const piece of clipWallPath(link,wallRange)) {
        path(piece,background,5.5,[],1,'butt');
        path(piece,wallColor,3.5,[3.5,2.5],1,'butt');
      }
    }
    const visiblePatches=supportedPatches.flatMap(points=>clipWallPath(points,wallRange));
    for (const points of visiblePatches) path(points,background,8,[],1,'butt');
    for (const points of visiblePatches) path(points,wallColor,5,[],1,'butt');
    if(useCentres) {
      const knots=new Set(this.centreGeometry.links.flatMap(link=>[link.points[0],link.points.at(-1)]));
      for(const p of knots)if(insideWallRange(p))marker(p,{r:2.8,fill:wallColor,ring:1,ringColor:background});
    }
    if (slam || aps?.length) {
      const estimates=slam && layers.showVehicles?slam.estimated:[];
      const actual=slam && layers.showSlamTruth?slam.reference:[];
      const color=token('slam-estimate',ink),entries=[],points=[];
      if(slam && layers.showSlamTruth)for(const line of slam.referenceTracks)path(line,trackColor,2.5,[],.8);
      if(slam && layers.showVehicles)for(const line of slam.tracks)path(line,color,2,[6,4],.95);
      for(let i=0;i<Math.min(actual.length,estimates.length);i++)path([actual[i],estimates[i]],muted,1,[3,3],.8);
      for(const [i,p] of actual.entries()){
        const at=marker(p,{r:6,fill:background,stroke:trackColor,lineWidth:2});
        const row=['V'+(i+1),at,trackColor];points.push(row);
        const q=estimates[i] && screen(estimates[i]);
        if(!q || Math.hypot(at[0]-q[0],at[1]-q[1])>16)entries.push(row);
      }
      for(const [i,p] of estimates.entries()){
        const [x,y]=screen(p);
        ctx.beginPath();ctx.moveTo(x-5,y);ctx.lineTo(x+5,y);ctx.moveTo(x,y-5);ctx.lineTo(x,y+5);
        ctx.strokeStyle=background;ctx.lineWidth=4;ctx.stroke();ctx.strokeStyle=color;ctx.lineWidth=2.5;ctx.stroke();
        const row=['V'+(i+1),[x,y],color];points.push(row);entries.push(row);
      }
      const apLabels=[];
      for(const [i,p] of (aps??[]).entries()){
        const [x,y]=screen(p);
        if(x<box.x || x>box.x+box.w || y<box.y || y>box.y+box.h)continue;
        ctx.beginPath();ctx.moveTo(x,y-7);ctx.lineTo(x+7,y);ctx.lineTo(x,y+7);ctx.lineTo(x-7,y);ctx.closePath();
        ctx.strokeStyle=background;ctx.lineWidth=4;ctx.stroke();ctx.strokeStyle=ink;ctx.lineWidth=2;ctx.stroke();
        const label=['AP'+(i+1),[x,y],ink];apLabels.push(label);points.push(label);
      }
      vehicleLabels(apLabels.concat(entries),points);
    }
    ctx.restore();
    ctx.font=uiFont(14);ctx.fillStyle=muted;ctx.strokeStyle=line;ctx.lineWidth=1;
    ctx.strokeRect(box.x,box.y,box.w,box.h);
    // Sparse labels at extreme zoom-out avoid overlaps; grid lines stay at 10 m.
    const labelStepX=Math.max(1,Math.ceil(48/(c.scaleX*10))),labelStepY=Math.max(1,Math.ceil(24/(c.scaleY*10)));
    for (const x of xs) if ((x/10)%labelStepX===0) { const sx=screen([x,0])[0];ctx.textAlign="center";ctx.fillText(String(x),sx,box.y+box.h+20); }
    let yTickWidth=0;
    for (const y of ys) if ((y/10)%labelStepY===0) {
      const label=String(y),sy=screen([0,y])[1];
      ctx.textAlign="right";ctx.fillText(label,box.x-9,sy+5);
      if (geometry) yTickWidth=Math.max(yTickWidth,ctx.measureText(label).width);
    }
    drawRich(ctx,String.raw`$x\,[\mathrm{m}]$`,box.x+box.w/2,box.y+box.h+38,{align:"center",color:muted});
    const titleX=geometry ? box.x-9-yTickWidth-8 : 17;
    ctx.save();ctx.translate(titleX,box.y+box.h/2);ctx.rotate(-Math.PI/2);drawRich(ctx,String.raw`$y\,[\mathrm{m}]$`,0,0,{align:"center",color:muted});ctx.restore();
    ctx.font=uiFont(14);ctx.fillStyle=muted;
    if (geometry) {
      if (!this.state.frame) { ctx.fillStyle=muted;ctx.textAlign="center";ctx.fillText(layers.showTruth ? "Wall preview · evaluation only" : "Run to show measured ranges and trajectories.",box.x+box.w/2,box.y+box.h/2); }
      return;
    }
    // Colour bar spans the plot height minus its two end labels.
    const colors=this.heatPalette,barX=width-42,barY=box.y+22,barH=Math.max(1,box.h-44),gradient=ctx.createLinearGradient(0,barY+barH,0,barY);
    colors.forEach((value,i) => gradient.addColorStop(i/(colors.length-1),rgb(value)));
    ctx.fillStyle=gradient;ctx.fillRect(barX,barY,12,barH);ctx.strokeStyle=line;ctx.strokeRect(barX,barY,12,barH);ctx.fillStyle=muted;ctx.textAlign="center";
    ctx.fillText(numberLabel(this.maxValue),barX+6,barY-7);ctx.fillText("0",barX+6,barY+barH+17);
    if (!this.state.frame) { ctx.fillStyle=muted;ctx.textAlign="center";ctx.fillText("No accumulated field yet.",box.x+box.w/2,box.y+box.h/2); }
  }
  async png() {
    await prepareCanvasMath();
    const plot=document.createElement("canvas"),out=document.createElement("canvas"),ratio=300/96;
    this.paint(plot,ratio);out.width=plot.width;out.height=plot.height+Math.round(86*ratio);
    const ctx=out.getContext("2d"),css=getComputedStyle(document.documentElement);
    ctx.fillStyle=css.getPropertyValue('--color-plot-bg').trim();ctx.fillRect(0,0,out.width,out.height);ctx.drawImage(plot,0,86*ratio);ctx.scale(ratio,ratio);
    ctx.fillStyle=css.getPropertyValue('--color-ink').trim();ctx.font='600 14px -apple-system, Arial';
    drawRich(ctx,this.state.heatField==='betaHat' ? String.raw`$\hat{\beta}$ [dimensionless]` : String.raw`$\bar{D}\,[\mathrm{m}^{-2}]$`,12,18,{weight:600});
    drawRich(ctx,`snapshot ${this.state.frame?.t ?? 0} · ${this.state.scaleMode==='log' ? String.raw`$\log(1+\mathrm{value})$` : 'linear'} color scale`,12,38);
    ctx.font=uiFont(14);ctx.fillText('Dashed wall: evaluation only',12,58);
    drawRich(ctx,this.state.aspectMode==='equal' ? 'Axes: equal metres' : String.raw`Axes: independent $x/y$ scale`,12,78);
    return new Promise((resolve,reject) => out.toBlob((blob) => blob ? resolve(blob) : reject(Error("PNG rendering failed.")),"image/png"));
  }
}

// Chart coordinates and typography use CSS pixels; device pixels are export/display only.
function chartSurface(canvas,{width=canvas.clientWidth,height=canvas.clientHeight,pixelRatio=window.devicePixelRatio || 1}={}) {
  if (width<1 || height<1) return null;
  const ratio=pixelRatio;
  const ctx=plotContext(canvas,width,height,ratio),css=getComputedStyle(document.documentElement),color=(name) => css.getPropertyValue(`--color-${name}`).trim();
  ctx.fillStyle=color("plot-bg");ctx.fillRect(0,0,width,height);
  return {ctx,width,height,color};
}
// Title is optional: when the card header already names the metric, the plot takes its space.
function chartAxes(surface,{title='',xLabel,yLabel,xmin,xmax,ymin,ymax,top=0,height=surface.height,compact=false,metreX=false,xTicks,yTicks,hideXZero=false,showYLabel=false,tight=false,topInset,bottomInset}) {
  compact ||= height<420;
  // Margins keep tick labels, axis titles and the chart title on separate lines.
  const {ctx,width,color}=surface,padTop=topInset ?? (compact ? (title ? 27 : 14) : (title ? 36 : 18)),padBottom=bottomInset ?? (compact ? 36 : 46);
  if (!(xmax>xmin)) xmax=xmin+1;
  if (!(ymax>ymin)) ymax=ymin+1;
  const tickSize=tight ? 12 : compact ? 14 : 15;
  ctx.font=uiFont(tickSize);
  const yValues=yTicks ?? [ymin,(ymin+ymax)/2,ymax];
  const left=tight ? 26+Math.ceil(Math.max(...yValues.map(v=>ctx.measureText(numberLabel(v)).width))) : compact && !showYLabel ? 58 : 72;
  const box={x:left,y:top+padTop,w:Math.max(1,width-left-14),h:Math.max(1,height-padTop-padBottom)};
  const x=(v) => box.x+(v-xmin)/(xmax-xmin)*box.w,y=(v) => box.y+box.h-(v-ymin)/(ymax-ymin)*box.h;
  const xs=xTicks ?? (metreX ? metreTicks(xmin,xmax) : Array.from({length:5},(_,i)=>xmin+(xmax-xmin)*i/4));
  drawGrid(ctx,box,xs.map(x),yTicks ? yTicks.map(y) : Array.from({length:5},(_,i)=>box.y+box.h*i/4),color('grid'));
  if (title) drawRich(ctx,title,12,top+(compact ? 17 : 24),{size:compact ? 15 : 16,weight:600,color:color("ink")});
  ctx.strokeStyle=color("line");ctx.lineWidth=1;ctx.strokeRect(box.x,box.y,box.w,box.h);
  ctx.font=uiFont(tickSize);ctx.fillStyle=color("ink-muted");
  for (const xx of xTicks ?? (metreX ? xs : [xmin,(xmin+xmax)/2,xmax])) {
    if (hideXZero && xx===0) continue;
    ctx.textAlign="center";ctx.fillText(numberLabel(xx),x(xx),box.y+box.h+(tight ? 13 : compact ? 16 : 20));
  }
  for (const yy of yValues) {
    ctx.textAlign="right";ctx.fillText(numberLabel(yy),box.x-(tight ? 5 : 9),y(yy)+(tight ? 4 : 5));
  }
  if (xLabel) drawRich(ctx,xLabel,box.x+box.w/2,top+height-(compact ? 3 : 6),{size:tickSize,align:"center",color:color("ink-muted")});
  if (!compact || showYLabel) { ctx.save();ctx.translate(tight ? 14 : 20,box.y+box.h/2);ctx.rotate(-Math.PI/2);drawRich(ctx,yLabel,0,0,{size:tickSize,align:"center",color:color("ink-muted")});ctx.restore(); }
  return {box,x,y};
}
function chartLine(surface,axes,points,color,dash=[],errorBars=false,dots=false,endDot=false) {
  const {ctx}=surface,{x,y,box}=axes;
  ctx.save();ctx.beginPath();ctx.rect(box.x,box.y,box.w,box.h);ctx.clip();
  ctx.strokeStyle=color;ctx.fillStyle=color;ctx.lineWidth=2;ctx.lineJoin="round";ctx.lineCap=dash.length ? "butt" : "round";ctx.setLineDash(dash);
  ctx.beginPath();let first=true;
  for (const p of points) {
    if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) { first=true;continue; }
    first ? ctx.moveTo(x(p.x),y(p.y)) : ctx.lineTo(x(p.x),y(p.y));first=false;
  }
  if (!dots) ctx.stroke();ctx.setLineDash([]);
  for (const p of points) if (Number.isFinite(p.x) && Number.isFinite(p.y)) {
    if (errorBars && Number.isFinite(p.sd)) {
      const xx=x(p.x),lo=y(p.y-p.sd),hi=y(p.y+p.sd);ctx.beginPath();ctx.moveTo(xx,lo);ctx.lineTo(xx,hi);ctx.moveTo(xx-5,lo);ctx.lineTo(xx+5,lo);ctx.moveTo(xx-5,hi);ctx.lineTo(xx+5,hi);ctx.stroke();
    }
    if (dots || errorBars) { ctx.beginPath();ctx.arc(x(p.x),y(p.y),4,0,Math.PI*2);ctx.fill(); }
  }
  ctx.restore();
  // Latest value: a filled end-dot with a surface ring, drawn unclipped at the frame edge.
  const last=endDot && points.findLast(p=>Number.isFinite(p.x) && Number.isFinite(p.y));
  if (last) { ctx.save();ctx.beginPath();ctx.arc(x(last.x),y(last.y),4.5,0,Math.PI*2);ctx.lineWidth=4;ctx.strokeStyle=surface.color("plot-bg");ctx.stroke();ctx.fillStyle=color;ctx.fill();ctx.restore(); }
}
function extent(points,includeZero=true) {
  const values=points.flatMap(p => Number.isFinite(p.y) ? [p.y-(p.sd ?? 0),p.y+(p.sd ?? 0)] : []);
  let min=values.length ? values.reduce((a,b)=>Math.min(a,b),Infinity) : 0,max=values.length ? values.reduce((a,b)=>Math.max(a,b),-Infinity) : 1;
  if (includeZero) min=Math.min(0,min);
  const padding=(max-min || 1)*.12;
  return [min<0 ? min-padding : 0,max+padding];
}
export function drawMetricHistory(canvas,evaluations,selection='all',snapshots=evaluations.at(-1)?.t ?? 60) {
  const surface=chartSurface(canvas);if (!surface) return;
  const metrics=[["precision","Centre precision [%]","%"],["recall","Observed recall [%]","%"],["firstSupportPrecision","First-support precision [%]","%"],["holdRate","Held / unselected [%]","%"],["offset","Signed offset [m]","m"],["p95","P95 distance [m]","m"],["offwall","off-wall [%]","%"]].filter(([key])=>selection==='all' || key===selection);
  metrics.forEach(([key,title,unit],k) => {
    const points=evaluations.map(e => ({x:e.t,y:e[key]==null ? NaN : e[key]*(unit==="%" ? 100 : 1)})),[ymin,ymax]=unit==="%" ? [0,100] : extent(points);
    // A single selected metric is already named by the card's selector.
    const axes=chartAxes(surface,{title:metrics.length>1 ? title.replace('[%]',String.raw`$[\%]$`).replace('[m]',String.raw`$[\mathrm{m}]$`) : '',xLabel:"snapshot",yLabel:unit==="%" ? String.raw`$\%$` : String.raw`$\mathrm{m}$`,xmin:0,xmax:Math.max(1,snapshots),ymin,ymax,top:k*surface.height/metrics.length,height:surface.height/metrics.length,compact:surface.height<420});
    chartLine(surface,axes,points,surface.color("eval"),[],false,false,true);
  });
}
export function drawSweep(canvas,aggregates,reference=[],metric='medianError',renderOptions={}) {
  const surface=chartSurface(canvas,renderOptions);if (!surface) return;
  const colors=["#0072b2","#d55e00","#009e73","#cc79a7"],roughness=renderOptions.roughness ?? [...new Set(aggregates.map(a => a.roughness))].sort((a,b) => a-b);
  const scale=metric==='recall' ? 100 : 1, metricLabel=metric==='recall' ? 'Observed recall' : 'Median distance';
  const all=aggregates.map(a => ({x:a.sigmaD,y:a[metric].mean == null ? NaN : scale*a[metric].mean,sd:a[metric].sd == null ? null : scale*a[metric].sd})),[ymin,ymax]=metric==='recall' ? [0,100] : extent([...all,...reference.map(a=>({y:a.medianError}))]);
  const xmin=Math.min(.05,...aggregates.map(a=>a.sigmaD)),xmax=Math.max(.3,...aggregates.map(a=>a.sigmaD));
  const legendRows=renderOptions.legendColumns ? Math.max(1,Math.ceil(roughness.length/renderOptions.legendColumns)) : 1;
  const legendHeight=36+(legendRows-1)*26;
  const axes=chartAxes(surface,{title:aggregates.some(a => a[metric].failed) ? `${aggregates.filter(a => a[metric].failed).length} ${renderOptions.failedMessage ?? 'failed conditions · see table'}` : `${metricLabel} · mean ${String.raw`$\pm$`} 1 SD`,xLabel:renderOptions.xLabel ?? String.raw`$\sigma_d\,[\mathrm{m}]$`,yLabel:renderOptions.yLabel ?? (metric==='recall' ? String.raw`$\%$` : String.raw`$\mathrm{m}$`),xmin,xmax,ymin,ymax,top:legendHeight,height:surface.height-legendHeight,showYLabel:renderOptions.showYLabel ?? false,yTicks:renderOptions.yTicks});
  const {ctx}=surface;let legendX=14;
  roughness.forEach((r,k) => {
    const legendY=renderOptions.legendColumns ? Math.floor(k/renderOptions.legendColumns)*26 : 0;
    if (renderOptions.legendColumns) legendX=14+(k%renderOptions.legendColumns)*(surface.width-28)/renderOptions.legendColumns;
    const color=colors[k%colors.length],points=aggregates.filter(a=>a.roughness===r).sort((a,b)=>a.sigmaD-b.sigmaD).map(a=>({x:a.sigmaD,y:a[metric].mean == null ? NaN : scale*a[metric].mean,sd:a[metric].sd == null ? null : scale*a[metric].sd}));
    chartLine(surface,axes,points,color,[],true);
    chartLine(surface,axes,reference.filter(a=>a.roughness===r).map(a=>({x:a.sigmaD,y:a.medianError})),color,[5,5]);
    // Legend: coloured line key, text in ink (identity never rides on text colour alone).
    ctx.save();ctx.strokeStyle=color;ctx.lineWidth=2.5;ctx.lineCap="round";ctx.beginPath();ctx.moveTo(legendX,19+legendY);ctx.lineTo(legendX+18,19+legendY);ctx.stroke();ctx.restore();
    legendX+=26+drawRich(ctx,String.raw`$\sigma$ = `+r+'${}^\\circ$',legendX+26,24+legendY,{size:15,color:surface.color("ink")})+22;
  });
}
/** Export paired sweep recall charts from aggregate results, independently of a selected frame.
 * Logical layout uses CSS pixels; the raster is generated at 300/96 pixels per CSS pixel.
 * Missing means remain gaps and an undefined sample SD never becomes a fabricated error bar.
 */
export async function sweepPng(aggregates) {
  if (!Array.isArray(aggregates)) throw new TypeError('Sweep aggregates must be an array.');
  const name=key=>recordedMethodName(aggregates.find(r=>r.method===key)?.protocol);
  const methods=aggregates.some(r=>r.method==='baseline')?[['guarded','WM-P'],['baseline','WM-F']]:[['echoSpline',name('echoSpline')??'EchoSpline'],['guarded',name('guarded')??'WM-P']];
  const rows=aggregates.filter(row=>methods.some(([method])=>row.method===method));
  if (!rows.length) throw new Error('Run a parameter sweep before exporting its charts.');
  if (rows.some(row=>!Number.isFinite(row.sigmaD) || !Number.isFinite(row.roughness) || !row.recall))
    throw new Error('Sweep results are missing condition settings or recall statistics.');
  const width=1200,margin=20,gap=24,panelWidth=(width-2*margin-gap)/2,pixelRatio=300/96;
  const roughness=[...new Set(rows.map(row=>row.roughness))].sort((a,b)=>a-b),legendRows=Math.max(1,Math.ceil(roughness.length/2));
  const panelHeight=440+(legendRows-1)*26,height=panelHeight+96;
  if (height*pixelRatio>32760) throw new Error('Too many roughness conditions for one PNG. Export the CSV or use a smaller sweep.');
  await prepareCanvasMath();
  const out=document.createElement('canvas'),surface=chartSurface(out,{width,height,pixelRatio});
  const {ctx,color}=surface;
  methods.forEach(([method,title],i)=>{
    const selected=rows.filter(row=>row.method===method),left=margin+i*(panelWidth+gap),panel=document.createElement('canvas');
    drawSweep(panel,selected,[],'recall',{width:panelWidth,height:panelHeight,pixelRatio,legendColumns:2,roughness,showYLabel:true,failedMessage:'failed conditions · nonfinite means not plotted',
      xLabel:String.raw`Range SD $\sigma_d\,[\mathrm{m}]$`,yLabel:String.raw`Observed recall $[\%]$`,yTicks:[0,25,50,75,100]});
    drawRich(ctx,title,left,28,{size:18,weight:600,color:color('ink')});
    ctx.drawImage(panel,left,40,panelWidth,panelHeight);
    if (!selected.some(row=>Number.isFinite(row.recall.mean)))
      drawRich(ctx,selected.length?'No defined recall means':'No completed conditions',left+panelWidth/2,40+panelHeight/2,{align:'center',color:color('ink-muted')});
  });
  drawRich(ctx,String.raw`Error bars: mean $\pm$ 1 sample SD across seeds; not confidence intervals.`,margin,height-28,{color:color('ink-muted')});
  drawRich(ctx,'Undefined means remain gaps; conditions with fewer than 2 valid seeds have no SD bar.',margin,height-8,{color:color('ink-muted')});
  return new Promise((resolve,reject)=>out.toBlob(blob=>blob?resolve(blob):reject(new Error('Sweep PNG rendering failed.')),'image/png'));
}

function emptyDiagnostic(surface, message) {
  const { ctx, width, height, color } = surface;
  drawRich(ctx, message, width/2, height/2, { align: 'center', color: color('ink-muted') });
}
export function drawHistogram(canvas,ratios) {
  const surface=chartSurface(canvas);if (!surface) return;
  if (!ratios.some(Number.isFinite)) { emptyDiagnostic(surface, 'No eligible ratio samples'); return; }
  const finite=ratios.filter(Number.isFinite),xmin=finite.reduce((a,b)=>Math.min(a,b),0),xmax=finite.reduce((a,b)=>Math.max(a,b),4),bins=30,step=(xmax-xmin)/bins,counts=Array(bins).fill(0);
  for (const v of finite) counts[Math.min(bins-1,Math.floor((v-xmin)/step))]++;
  const density=counts.map((n,k) => ({x:xmin+(k+.5)*step,y:finite.length ? n/(finite.length*step) : 0}));
  // Chi-square density has support only on positive ratios. Negative empirical
  // ratios stay visible, but must not acquire a fictitious theoretical tail.
  const theoretical=Array.from({length:160},(_,k) => {const x=Math.max(.02,xmax*(k+.5)/160);return{x,y:Math.exp(-x/2)/Math.sqrt(2*Math.PI*x)};});
  const [,ymax]=extent([...density,...theoretical]);
  const axes=chartAxes(surface,{title:String.raw`Ratio density · dashed $\chi^2_1$`,xLabel:String.raw`$z=(\rho-\rho^*)/\varsigma$`,yLabel:"density",xmin,xmax,ymin:0,ymax});
  const {ctx}=surface;ctx.save();ctx.beginPath();ctx.rect(axes.box.x,axes.box.y,axes.box.w,axes.box.h);ctx.clip();ctx.fillStyle=surface.color("eval");
  for (const p of density) ctx.fillRect(axes.x(p.x-step*.45),axes.y(p.y),(axes.x(xmin+step)-axes.x(xmin))*.9,axes.y(0)-axes.y(p.y));
  ctx.restore();chartLine(surface,axes,theoretical,surface.color("ink"),[6,5]);
}
export function drawProfile(canvas,cells,xRange=[0,60]) {
  const surface=chartSurface(canvas);if (!surface) return;
  if (!cells.length) { emptyDiagnostic(surface, 'No profile selected'); return; }
  const fields=[["delta",String.raw`$\delta\,[\mathrm{deg}]$`,String.raw`$\mathrm{deg}$`,180/Math.PI],["w","$w(s)$ · dimensionless","$w$",1],["lambda",String.raw`$\Lambda(s)$ · expected count / cell`,"count",1]];
  fields.forEach(([key,title,unit,multiplier],k) => {
    const all=cells.map(c=>({x:c.s[0],y:c[key]*multiplier})),[ymin,ymax]=extent(all),axes=chartAxes(surface,{title,xLabel:String.raw`$x\,[\mathrm{m}]$ · lower solid / upper dashed`,yLabel:unit,xmin:xRange[0],xmax:xRange[1],ymin,ymax,top:k*surface.height/3,height:surface.height/3,metreX:true});
    for (const wall of [0,1]) chartLine(surface,axes,cells.filter(c=>c.wall===wall).map(c=>({x:c.s[0],y:c[key]*multiplier})),surface.color("eval"),wall ? [6,4] : []);
  });
}
export function drawCounts(canvas,counts,predicted) {
  const surface=chartSurface(canvas);if (!surface) return;
  if (!counts.some((n,k)=>Number.isFinite(n) && Number.isFinite(predicted[k]))) { emptyDiagnostic(surface, 'No count samples'); return; }
  const points=counts.map((n,k)=>({x:predicted[k],y:n})).filter(p=>Number.isFinite(p.x)&&Number.isFinite(p.y)),maximum=Math.max(1,...points.flatMap(p=>[p.x,p.y]))*1.1;
  const axes=chartAxes(surface,{title:"Diffuse count · dashed $y=x$",xLabel:"Locally predicted count",yLabel:"Actual count",xmin:0,xmax:maximum,ymin:0,ymax:maximum});
  chartLine(surface,axes,[{x:0,y:0},{x:maximum,y:maximum}],surface.color("ink"),[5,5]);
  chartLine(surface,axes,points,surface.color("eval"),[],false,true);
}

/** Shared-axis comparison; one solid and one dashed curve distinguish methods.
 * Missing precision stays a gap. No smoothing, interpolation of missing data or CI.
 */
// Both traces share a linear metre scale. Only the first ten snapshots may overflow.
// Wait for every visible trace to reach the focus region so its end dot stays in frame.
function positionZoom(series) {
  let peak, lateMax=0;
  for (const line of series) {
    const last=line.findLast(p=>Number.isFinite(p.y));
    if (last && last.x<=10) return;
    for (const p of line) {
      if (!Number.isFinite(p.y)) continue;
      if (p.x>10) lateMax=Math.max(lateMax,p.y);
      else if (!peak || p.y>peak.y) peak=p;
    }
  }
  // Round up with headroom, keeping a 1 cm midpoint for a zero-error run.
  const step=10**Math.floor(Math.log10(Math.max(.01,lateMax)));
  const ymax=Math.max(.02,Math.ceil(lateMax*1.12/step)*step);
  if (peak && peak.y>=2*ymax) return {peak,ymax};
}

export function drawComparisonHistory(canvas,evaluations,selection='mapF1',snapshots=120,mode='compare',kind='linear',legacy=false,rightSolo=false,leftSolo=mode==='echoSpline',poseScale='auto') {
  const surface=chartSurface(canvas);if(!surface)return;
  const single=mode!=='compare' && !leftSolo && !rightSolo;
  const pose=selection==='poseRmseM';
  const percent = single ? ['recall','mapF1'].includes(selection) : !pose && selection !== 'p95';
  const count = single && ['missing','count','falseBridges'].includes(selection);
  const series = [[], []];
  for (const e of evaluations) {
    const pair = single ? interpolationPair(e, mode, kind) : rightSolo?[e.methods?.guarded,null]:mode==='echoSpline'?[e.methods?.echoSpline,null]:legacy||e.methods?.baseline?[e.methods?.guarded,e.methods?.baseline]:[e.methods?.echoSpline,e.methods?.guarded];
    pair.forEach((record, i) => {
      const value = !single && selection==='mapF1' ? interpolationResult(record,kind)?.mapF1 : record?.[selection];
      series[i].push({x:e.t, y:value==null ? NaN : value*(percent ? 100 : 1)});
    });
  }
  if(pose && !series.some(line=>line.some(p=>Number.isFinite(p.y)))){
    emptyDiagnostic(surface,'Waiting for position estimates');
    return;
  }
  const zoom=pose && poseScale==='auto' && positionZoom(series);
  let [ymin,ymax]=percent?[0,100]:zoom ? [0,zoom.ymax] : extent(series.flat());
  let yTicks = percent ? [0,25,50,75,100] : undefined;
  if (count) {
    const peak = series.flat().reduce((max,p) => Number.isFinite(p.y) ? Math.max(max,p.y) : max,0);
    const step = Math.max(1, Math.ceil(peak / 4));
    ymax = Math.max(step, Math.ceil(peak / step) * step);
    yTicks = Array.from({length:ymax / step + 1},(_,i)=>i * step);
  }
  const xmax=Math.max(1,snapshots),xTicks=Array.from({length:Math.floor(xmax/20)+1},(_,i)=>20*i);
  // Short runs still show their endpoint; longer runs retain the fixed 20-snapshot scale.
  if (xmax<20) xTicks.push(xmax);
  const metricLabels={surfacePrecision:['Surface precision [%]','Precision [%]'],mapF1:['Map $F_1$ [%]','Map $F_1$ [%]'],missing:['Missed wall samples','Missed samples'],count:['Gaps joined','Gaps joined'],lengthM:['Added length [m]','Added [m]'],offWallM:['Off-wall added [m]','Off-wall [m]'],falseBridges:['Off-wall joins','Off-wall joins'],mapRecall:['Map recall [%]','Map recall [%]'],precision:['Centre precision [%]','Precision [%]'],recall:['Observed recall [%]','Recall [%]'],firstSupportPrecision:['First support [%]','First support [%]'],holdRate:['Held / unselected [%]','Held [%]'],p95:['P95 distance [m]','P95 [m]'],offwall:['Off-wall centres [%]','Off-wall [%]']};
  const labelKey = single && selection === 'recall' ? 'mapRecall' : selection;
  const yLabel=((single && ['centre','checked'].includes(kind) && centreMetricNames[selection] ? centreMetricNames[selection] : metricLabels[labelKey])?.[surface.height<170?1:0] ?? (percent?'[%]':'[m]')).replace('[%]',String.raw`$[\%]$`).replace('[m]',String.raw`$[\mathrm{m}]$`);
  const tight=pose || surface.width<=560;
  const short=pose && surface.height<82;
  const axes=chartAxes(surface,{xLabel:tight && !short ? 'Snapshot' : '',yLabel,xmin:0,xmax,ymin,ymax,compact:true,xTicks,yTicks,hideXZero:true,showYLabel:!pose,tight,topInset:zoom ? 15 : tight ? 9 : 16,bottomInset:short ? 18 : tight ? 30 : 26});
  // Keep the interpolated trace visible when both histories coincide.
  for (const i of single ? [1,0] : [0,1]){
    const secondary=i || rightSolo;
    const color=surface.color(secondary ? 'baseline' : 'accent');
    chartLine(surface,axes,series[i],color,secondary ? [6,4] : [],false,false,true);
    if (zoom && series[i].includes(zoom.peak)) {
      const {ctx,width}=surface,x=axes.x(zoom.peak.x),label=numberLabel(zoom.peak.y)+' m';
      ctx.save();ctx.fillStyle=color;ctx.font=uiFont(12,600);
      ctx.beginPath();ctx.moveTo(x,2);ctx.lineTo(x-4,10);ctx.lineTo(x+4,10);ctx.fill();
      const flip=x+8+ctx.measureText(label).width>width;
      ctx.textAlign=flip?'right':'left';ctx.fillText(label,x+(flip?-8:8),11);ctx.restore();
    }
  }
  return zoom?.peak;
}

/** Link user navigation only; each view retains its own data and heatmap. */
export function linkMapCameras(left,right,enabled=()=>true) {
  for (const [source,target] of [[left,right],[right,left]]) source.onCameraChange=()=>{
    if (!enabled()) return;
    target.camera=source.camera ? {...source.camera} : null;
    target.auto=source.auto;target.fullDomain=source.fullDomain;target.fitBounds=source.fitBounds;target.draw();
  };
}

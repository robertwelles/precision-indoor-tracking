// Monte-Carlo of the real positioning core: 22 x 16 m floor, 4 corner anchors.
const P=require('../src/positioning.js');const fs=require('fs');
let seed=7;const rnd=()=>{seed=(seed*1103515245+12345)%2147483648;return seed/2147483648};
const gauss=()=>{let u=0,v=0;while(!u)u=rnd();while(!v)v=rnd();return Math.sqrt(-2*Math.log(u))*Math.cos(2*Math.PI*v)};
const A=[{id:1,x:0,y:0},{id:2,x:22,y:0},{id:3,x:0,y:16},{id:4,x:22,y:16}];
// 1) GDOP grid
const g=[];for(let y=0;y<=16;y+=0.25){const row=[];for(let x=0;x<=22;x+=0.25){const s=P.multilaterate(A,A.map(a=>Math.hypot(a.x-x,a.y-y)));row.push(s.gdop)}g.push(row)}
// also a collinear layout
const B=[{id:1,x:0,y:8},{id:2,x:7,y:8.5},{id:3,x:15,y:7.5},{id:4,x:22,y:8}];
const g2=[];for(let y=0;y<=16;y+=0.25){const row=[];for(let x=0;x<=22;x+=0.25){const s=P.multilaterate(B,B.map(a=>Math.hypot(a.x-x,a.y-y)));row.push(Math.min(s.gdop,20))}g2.push(row)}
// 2) Static error vs range noise
const noise=[0.02,0.05,0.10,0.15,0.20,0.30];const stat={};
for(const sd of noise){const e=[];for(let k=0;k<4000;k++){const x=1+rnd()*20,y=1+rnd()*14;const s=P.multilaterate(A,A.map(a=>Math.hypot(a.x-x,a.y-y)+sd*gauss()));e.push(Math.hypot(s.x-x,s.y-y))}e.sort((a,b)=>a-b);stat[sd]={p50:e[2000],p95:e[3800],all:sd===0.10?e:undefined}}
// 3) Walking track with filters, 10 Hz, sigma 0.10 m, 5% dropped anchors
const path=[];const pts=[[3,3],[3,13],[8,13],[8,3],[13,3],[13,13],[19,13],[19,3]];
for(let i=0;i<pts.length-1;i++){const [x0,y0]=pts[i],[x1,y1]=pts[i+1];const L=Math.hypot(x1-x0,y1-y0);const n=Math.round(L/1.2*10);for(let k=0;k<n;k++)path.push([x0+(x1-x0)*k/n,y0+(y1-y0)*k/n])}
const filt={};for(const f of ['none','ema','oneeuro','kalman']){const pl=new P.Pipeline({anchors:A,filter:f});const out=[];let err=[];
 path.forEach(([x,y],i)=>{const r=A.filter(()=>rnd()>0.05).map(a=>({id:a.id,d:Math.hypot(a.x-x,a.y-y)+0.10*gauss()}));const o=pl.update(r,i/10);if(o.ok){out.push([o.x,o.z]);err.push(Math.hypot(o.x-x,o.z-y))}else out.push(null)});
 err.sort((a,b)=>a-b);filt[f]={track:out,p50:err[err.length>>1],p95:err[Math.floor(err.length*.95)]}}
fs.writeFileSync(require('path').join(__dirname,'results.json'),JSON.stringify({g,g2,B,stat,path,filt}));
console.log(JSON.stringify(Object.fromEntries(Object.entries(stat).map(([k,v])=>[k,[v.p50.toFixed(3),v.p95.toFixed(3)]]))));
console.log(JSON.stringify(Object.fromEntries(Object.entries(filt).map(([k,v])=>[k,[v.p50.toFixed(3),v.p95.toFixed(3)]]))));

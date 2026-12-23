/* IronClad mechanical rig: rigid parts, hinge joints, 2-bone leg IK, aimed pistons. Units cm, bind = T-pose, +x = his left, +z = front */
const ICRIG=(function(){
  const S=['L','R'], sg={L:1,R:-1}, B=['body'];
  S.forEach(s=>['shoulder','forearm','hand','thigh','shin','pistonUp','pistonLo','heel','foot','toe','wheel'].forEach(n=>B.push(n+s)));
  const P={cog:[0,108,-14.5],shoulder:[45,148.5,-6.5],elbow:[68.5,147.5,-6.5],wrist:[127,150,-6.5],hip:[21,108,-14.5],knee:[31,56.5,-14.5],ankle:[31,11,-14.5],
    toe:[31,5,2],pTop:[31,80.5,-2.5],pBot:[31,32,8.5],hTop:[31,43.5,-24],hBot:[31,14,-30]};
  const M=THREE.Matrix4,V=THREE.Vector3; const v=(k,s)=>new V(P[k][0]*(s?sg[s]:1),P[k][1],P[k][2]);
  const E=new THREE.Euler();
  const rot=(p,x,y,z,o)=>new M().makeTranslation(p.x,p.y,p.z).multiply(new M().makeRotationFromEuler(E.set(x,y,z,o||'YXZ'))).multiply(new M().makeTranslation(-p.x,-p.y,-p.z));
  const TH=P.hip[1]-P.knee[1], SH=P.knee[1]-P.ankle[1];
  const neutral=()=>({y:-5,z:1,x:0,pitch:0,yaw:0,roll:0,L:{sw:0,el:1.2,tw:0,wr:.12},R:{sw:0,el:1.2,tw:0,wr:.12},fL:{y:0,z:0,p:0,t:0,s:0,yaw:.12},fR:{y:0,z:0,p:0,t:0,s:0,yaw:.12}});
  const pose=q=>{ const o={}; const cg=v('cog');
    o.body=new M().makeTranslation(q.x,q.y,q.z).multiply(rot(cg,q.pitch,q.yaw,q.roll)); const inv=o.body.clone().invert();
    S.forEach(s=>{ const g=sg[s],a=q[s],f=q['f'+s];
      o['shoulder'+s]=o.body.clone().multiply(rot(v('shoulder',s),a.sw,0,0));
      o['forearm'+s]=o['shoulder'+s].clone().multiply(rot(v('elbow',s),0,0,-g*a.el)).multiply(rot(v('wrist',s),a.tw,0,0));
      o['hand'+s]=o['forearm'+s].clone().multiply(rot(v('wrist',s),0,0,-g*a.wr));
      /* leg: foot target in the world, solved back to the hip */
      const ank=v('ankle',s), foot=new M().makeTranslation(0,f.y,f.z).multiply(rot(new V(ank.x,0,ank.z),0,g*f.yaw,0));
      const ball=v('toe',s); foot.multiply(f.p>0?rot(new V(ball.x,1,ball.z),f.p,0,0):rot(new V(ank.x,1,ank.z),f.p,0,0));
      const hip=v('hip',s), t=ank.clone().applyMatrix4(foot).applyMatrix4(inv).sub(new V(ank.x,hip.y,hip.z));
      const roll=Math.atan2(t.x,-t.y), dy=-Math.hypot(t.x,t.y), d=Math.min(TH+SH-.02,Math.hypot(dy,t.z)), aim=Math.atan2(-t.z,-dy);
      const A=Math.acos(Math.max(-1,Math.min(1,(TH*TH+d*d-SH*SH)/(2*TH*d)))), K=Math.PI-Math.acos(Math.max(-1,Math.min(1,(TH*TH+SH*SH-d*d)/(2*TH*SH))));
      const hp=new V(ank.x,hip.y,hip.z);
      o['thigh'+s]=o.body.clone().multiply(rot(hp,0,0,roll)).multiply(rot(hp,aim-A,0,0));
      o['shin'+s]=o['thigh'+s].clone().multiply(rot(v('knee',s),K,0,0));
      const at=ank.clone().applyMatrix4(o['shin'+s]), af=ank.clone().applyMatrix4(foot); o['foot'+s]=new M().makeTranslation(at.x-af.x,at.y-af.y,at.z-af.z).multiply(foot);
      o['toe'+s]=o['foot'+s].clone().multiply(rot(ball,-f.t,0,0));
      o['wheel'+s]=o['foot'+s].clone().multiply(rot(ank,f.s,0,0));
      /* pistons: each half pivots on its own pin and aims at the other pin */
      const aimAt=(par,pin,tgt,tpar)=>{ const p=v(pin,s),r=v(tgt,s),w=r.clone().applyMatrix4(o[tpar+s]).applyMatrix4(o[par+s].clone().invert());
        return o[par+s].clone().multiply(rot(p,Math.atan2(w.z-p.z,w.y-p.y)-Math.atan2(r.z-p.z,r.y-p.y),0,0)); };
      o['pistonUp'+s]=aimAt('thigh','pTop','pBot','shin'); o['pistonLo'+s]=aimAt('shin','pBot','pTop','thigh'); o['heel'+s]=aimAt('shin','hTop','hBot','foot'); });
    return o; };
  /* clips: each writes control values, so clips can be blended before solving */
  const sin=Math.sin, PI2=Math.PI*2, sm=(a,b,x)=>{x=Math.min(1,Math.max(0,(x-a)/(b-a)));return x*x*(3-2*x)};
  const clip={
    idle:{len:4,f(p){const q=neutral(),a=p*PI2; q.y=-6+sin(a)*1.1; q.x=sin(a)*1.6; q.roll=-sin(a)*.012; q.pitch=.03+sin(a+.5)*.012; q.yaw=sin(a)*.035;
      q.L.sw=-.06+sin(a+1)*.05; q.R.sw=-.06-sin(a+1)*.05; q.L.el=1.18+sin(a)*.03; q.R.el=1.18-sin(a)*.03; q.L.wr=q.R.wr=.14+sin(a+2)*.05; q.fL.z=5; q.fR.z=-5; return q;}},
    walk:{len:1.25,f(p){const q=neutral(),a=p*PI2; const leg=(f,u)=>{u=((u%1)+1)%1; const st=.6,L=15;
        if(u<st){const k=u/st; f.z=L-2*L*k; f.p=k<.16?-.26*(1-k/.16):k>.72?.42*sm(.72,1,k):0; f.t=k>.72?.42*sm(.72,1,k):0;}
        else{const k=(u-st)/(1-st); f.z=-L+2*L*sm(0,1,k); f.y=13*sin(k*Math.PI)*(1-.25*k); f.p=.42*(1-sm(0,.5,k))-.26*sm(.55,1,k); f.t=.42*(1-sm(0,.35,k));} f.yaw=.05;};
      leg(q.fL,p); leg(q.fR,p+.5); q.y=-9+sin(a*2-.6)*1.5; q.x=sin(a+.2)*3; q.roll=-sin(a+.2)*.035; q.yaw=-Math.cos(a+.2)*.09; q.pitch=.07;
      q.L.sw=Math.cos(a)*.42; q.R.sw=-Math.cos(a)*.42; q.L.el=q.R.el=1.22; q.L.wr=q.R.wr=.22; return q;}},
    wave:{len:3,f(p){const q=neutral(),a=p*PI2,u=sm(0,.18,p)*(1-sm(.82,1,p)); q.y=-6; q.x=-2.5*u; q.roll=.05*u; q.yaw=-.14*u; q.L.el=1.18;
      q.R.el=1.18-(1.18+.95)*u+sin(p*PI2*4)*.2*u; q.R.wr=.12-sin(p*PI2*4-.9)*.32*u; q.R.sw=-.12*u; q.R.tw=-1.2*u; q.L.sw=-.05; q.fL.z=5; q.fR.z=-5; return q;}},
    drive:{len:2,f(p){const q=neutral(),a=p*PI2; q.y=-19+sin(a*2)*.8; q.z=-2; q.pitch=.24; q.x=sin(a)*3; q.roll=-sin(a)*.07; q.yaw=sin(a+.6)*.06;
      ['L','R'].forEach((s,i)=>{const f=q['f'+s]; f.s=p*PI2*4; f.z=(i?-1:1)*(7+sin(a)*4); f.p=-.07; f.yaw=.03; q[s].sw=.5+(i?1:-1)*sin(a)*.08; q[s].el=1.02; q[s].wr=.1;}); return q;}}
  };
  const mix=(a,b,k)=>{const r={};for(const n in a) r[n]=typeof a[n]==='object'?mix(a[n],b[n],k):a[n]+(b[n]-a[n])*k;return r;};
  /* 12-second performance: wave, walk, drive, and back; dist = ground covered, for scrolling the floor */
  const LEN=12, show=time=>{ const t=((time%LEN)+LEN)%LEN; const wv=t<3.4||t>11.4?clip.wave.f(t>11.4?0:Math.min(1,t/3)):null, wk=t>2.8&&t<8?clip.walk.f(((t-2.8)/1.25)%1):null, dr=t>7.2?clip.drive.f(((t-7.2)/2)%1):null;
    let q=wv||wk||dr; if(t>2.8&&t<3.4) q=mix(wv,wk,sm(2.8,3.4,t)); if(t>7.2&&t<8) q=mix(wk,dr,sm(7.2,8,t)); if(t>11.4) q=mix(dr,wv,sm(11.4,12,t));
    if(t>7.2){const k=sm(7.2,8,t)*(1-sm(11.4,12,t)), sp=(t-7.2)/2*PI2*4; q.fL.s=q.fR.s=sp;}
    const v=u=>40*sm(2.8,3.4,u)*(1-sm(7.2,8,u))+126*sm(7.2,8,u)*(1-sm(11.3,12,u)); return {q,speed:v(t),t}; };
  return {B,P,S,pose,clip,mix,neutral,show,LEN};
})();

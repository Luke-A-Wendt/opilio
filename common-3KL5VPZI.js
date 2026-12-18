var{abs:ui,sin:$r,cos:Yr,hypot:rT,min:pr,max:Eo,PI:tp,sqrt:tu,atan2:Ss,acos:ep}=Math,sT=tp*2,ie=.002,He=3.1,Bn=1.6,Ms=4.75,xe=.052,Ui=.32,Fn=2.04,Dn=1.71,pn=2.53,nc=["L1","L2","L3","L4","R4","R3","R2","R1"],ti=[2600,10500,6800,3200],np=[30,240,120,60],To=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],ee=(i,t,e)=>Eo(t,pr(e,i)),cn=i=>[0,1,2,3,4,5,6,7].filter(t=>i>>t&1),Ke=nc.map((i,t)=>(t+.5)*tp/4),Ao=Ke.map(Yr),Co=Ke.map($r);function fi(i,t,e,n,r,s=0){let a=t*Ao[i]+e*Co[i]-Ui,l=e*Ao[i]-t*Co[i],u=tu(a*a+l*l),h=ee(.07+.52*(u-2.85),-.64,1.1),d=-tu(pn*pn-h*h),f=u-h,p=n-d,g=(f*f+p*p-Fn*Fn-Dn*Dn)/(2*Fn*Dn),x=-ep(ee(g,-.998,.998)),b=Ss(p,f)-Ss(Dn*$r(x),Fn+Dn*Yr(x));return r[s]=Ss(l,a),r[s+1]=b,r[s+2]=x,r[s+3]=Ss(d,h)-b-x,pr(1-g,.95-ui(r[s]))}function Ro(i,t=0){let e=1/0;for(let n=0;n<4;n++)e=pr(e,i[t+n]-To[n][0],To[n][1]-i[t+n]);return e}var eu=()=>0,nu='<geom type="plane" size="0 0 .1"/>',Qh=new WeakMap;function Jd(i){if(!i||typeof i!="object")return{height:eu,ground:nu,obstacles:"",asset:""};if(Qh.has(i))return Qh.get(i);let t={key:i.key,ground:nu,asset:"",height:eu},e=(n,r)=>i.height(n,r);if(i.height&&!i.stairs&&!i.flat&&!["track","flat","village","slalom"].includes(i.key)){let r=i.paving?1+180/i.paving.step:721,s=180/(r-1),a=new Float32Array(r*r),l=0,u=0;for(let h=0;h<r;h++)for(let d=0;d<r;d++){let f=e(d*s-90,h*s-90);if(!Number.isFinite(f))throw Error("Invalid terrain height");a[h*r+d]=f,l=pr(l,f),u=Eo(u,f)}if(u-l>1e-5){let h=u-l;for(let d=0;d<a.length;d++)a[d]=(a[d]-l)/h;t.asset='<hfield name="terrain" size="'+[90,90,h,.4].join(" ")+'" nrow="'+r+'" ncol="'+r+'"/>',t.ground='<geom type="hfield" hfield="terrain" pos="0 0 '+l+'"/>',t.init=d=>d.hfield_data.set(a),t.height=e,t.span=90,t.spacing=s}}if(t.surfaceKinds=["ground",...(i.obstacles||[]).map(n=>n.kind||"solid")],t.obstacles=(i.obstacles||[]).map(({x:n,y:r,rx:s,ry:a,z:l,h:u})=>{let h=l??(i.height?e(n,r):0);if(![n,r,s,a,h,u].every(Number.isFinite)||pr(s,a,u)<=0)throw Error("Invalid obstacle");return'<geom type="box" size="'+[s,a,u/2].join(" ")+'" pos="'+[n,r,h+u/2].join(" ")+'"/>'}).join(""),i.stairs){let{start:n,run:r,rise:s,count:a,extent:l=160}=i.stairs;t.height=e;for(let u=0;u<a;u++){let h=n+u*r,d=u===a-1?l:n+(u+1)*r,f=(u+1)*s;t.obstacles+='<geom type="box" size="'+[(d-h)/2,l,f/2].join(" ")+'" pos="'+[(h+d)/2,0,f/2].join(" ")+'"/>',t.surfaceKinds.push("ground")}}return Qh.set(i,t),t}function Kd(i,t,e){let n=nc[i],r=(s,a,l)=>'<joint name="'+n+s+'" axis="'+a+'" range="'+l+'" armature="'+(t?0:e[s])+'" damping="'+(t?12:30)+'"/>';return'<body name="'+n+'" '+(t?"":'pos="'+[Ui*Ao[i],Ui*Co[i],0].join(" ")+'" euler="0 0 '+Ke[i]+'"')+">"+(t?"<freejoint/>":r(0,"0 0 1","-.95 .95")+r(1,"0 -1 0","-.60 2.05"))+'<geom type="capsule" size=".035" fromto="0 0 0 2.04 0 0" mass="3.5"/><geom type="sphere" size=".066" pos="2.04 0 0" mass="3.25"/><body pos="2.04 0 0">'+r(2,"0 -1 0","-2.95 -.11")+'<geom type="capsule" size=".023" fromto="0 0 0 1.71 0 0" mass="3"/><geom type="sphere" size=".051" pos="1.71 0 0" mass="2.5"/><body pos="1.71 0 0">'+r(3,"0 -1 0","-2.80 .75")+'<geom type="capsule" size=".016" fromto="0 0 0 2.47 0 0" mass="2.5"/><geom name="pad'+i+'" type="sphere" size=".052" pos="2.53 0 0" mass=".875"/></body></body></body>'}function Cx(i,t=0,e=np,n={}){let r=cn(i),s=cn(t);return typeof n=="string"&&(n={ground:n}),`<mujoco model="Opilio 10"><compiler angle="radian" autolimits="true"/>
 <option timestep=".002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="5" iterations="36"/>
 <default><geom condim="3" friction=".85 .004 .0001" solref=".032 1" solimp=".85 .96 .006"/></default>
 <asset>${n.asset||""}</asset>
 <worldbody>${n.ground||nu}
 <body name="hull" pos="0 0 3.1"><freejoint/>
 <inertial pos="0 0 -.00275" mass="125" diaginertia="4.2 4.2 6.6405395"/>
 <geom type="ellipsoid" size=".37 .37 .203"/><geom type="cylinder" size=".318 .050" pos="0 0 -.143"/>
 ${r.map(a=>Kd(a,!1,e)).join("")}</body>
 ${s.map(a=>Kd(a,!0,e)).join("")}${n.obstacles||""}</worldbody>
 <contact>${s.map(a=>'<exclude body1="hull" body2="'+nc[a]+'"/>').join("")}</contact>
 <actuator>${r.map(a=>ti.map((l,u)=>'<motor joint="'+nc[a]+u+'" ctrlrange="-'+l+" "+l+'"/>').join("")).join("")}</actuator>
 </mujoco>`}var Rx=new Set(["car","stone","slab","roof","step"]),Px=["upper link","upper hinge","middle link","lower hinge","lower link","pad"],Qd=i=>({i,stillSince:null,settled:!1,links:[0,1,2].map(()=>({pos:[0,0,0],quat:[1,0,0,0]}))}),ic=class i{constructor(t,e=255,n=Ke.map(s=>[3.17*Yr(s),3.17*$r(s)]),r={}){this.M=t,this.q=new Float64Array(39),this.v=new Float64Array(38),this.u=new Float64Array(32),this.fz=new Float64Array(8),this.fit=Array.from({length:8},()=>[0,0,0]),this.t=r.debrisSource?.t??0,this.loose=0,this.clip=this.contacts=0,this.fault="",this.arm=r.arm||np,this.scale=r.scale||1,this.world=r.world&&Array.isArray(r.world.obstacles)?Jd(r.world):r.world??Jd(r.course),this.height=this.world.height||eu,this.extra=r.extra||0,this.hipHeight=ee(r.hipHeight??He,Bn,Ms);let s=r.x??0,a=r.y??0,l=r.z??this.hipHeight+this.extra+this.height(s,a),u=r.yaw??0,h=Yr(u),d=$r(u);this.q.set([s,a,l,Yr(u/2),0,0,$r(u/2)]);for(let f=0;f<8;f++){let[p,g]=n[f],x=this.height(s+h*p-d*g,a+d*p+h*g);(this.extra||this.hipHeight>He?di:fi)(f,p,g,xe+x-l,this.q,7+f*4)}this.workPositive=this.workNegative=this.absPower=this.violationTime=this.torque2Integral=this.jointViolation=0,this.jointMargin=1/0,this.buf=new t.DoubleBuffer(6);try{this.build(e,r.debrisSource)}catch(f){throw i.prototype.destroy.call(this),f}}build(t,e){let{M:n,m:r,d:s,q:a,v:l}=this,u={},h=this.debris||[];if(!r&&e?.loose){this.loose=e.loose;for(let{i:p,b:g,c:x,stillSince:b,settled:y}of e.debris)u[p]=[e.d.qpos.slice(g,g+9),e.d.qvel.slice(x,x+8)],h.push({...Qd(p),settled:y,stillSince:b})}if(r){n.mj_forward(r,s);for(let p of this.debris)u[p.i]=[s.qpos.slice(p.b,p.b+9),s.qvel.slice(p.c,p.c+8)];for(let p=0;p<this.active.length;p++){let g=this.active[p];if(t>>g&1)continue;let x=2+3*p;n.mj_objectVelocity(r,s,n.mjtObj.mjOBJ_XBODY.value,x,this.buf,0);let[b,y,_,w,E,S]=this.buf.GetView(),A=s.xmat,C=x*9;u[g]=[[...s.xpos.slice(3*x,3*x+3),...s.xquat.slice(4*x,4*x+4),a[9+g*4],a[10+g*4]],[w,E,S,...[0,1,2].map(L=>b*A[C+L]+y*A[C+L+3]+_*A[C+L+6]),l[8+g*4],l[9+g*4]]],this.loose|=1<<g}}this.src=Cx(t,this.loose,this.arm,this.world);let d=this.m=n.MjModel.from_xml_string(this.src);this.world.init?.(d);let f=this.d=new n.MjData(d);this.mask=t,this.active=cn(t),this.mass=125+15.625*this.active.length,f.qpos.set(a.subarray(0,7)),f.qvel.set(l.subarray(0,6)),f.time=this.t,this.hullGeom=d.geom_bodyid.indexOf(1),this.pad=new Int16Array(d.ngeom).fill(-1),this.bgeom=this.hullGeom+2+6*this.active.length,this.endGeom=this.bgeom+6*cn(this.loose).length,this.active.forEach((p,g)=>{f.qpos.set(a.subarray(7+4*p,11+4*p),7+4*g),f.qvel.set(l.subarray(6+4*p,10+4*p),6+4*g),this.pad[this.hullGeom+7+6*g]=p}),this.debris=cn(this.loose).map((p,g)=>{let x=h.find(y=>y.i===p)||Qd(p),b=this.active.length;return x.root=2+3*(b+g),x.b=7+4*b+9*g,x.c=6+4*b+8*g,f.qpos.set(u[p][0],x.b),f.qvel.set(u[p][1],x.c),x}),r&&(s.delete(),r.delete()),n.mj_forward(d,f),this.read()}detach(t){this.detachMask(this.mask&~(1<<t))}detachMask(t){(t&this.mask)!==this.mask&&(this.build(t&this.mask),this.u.fill(0))}updateDebris(){let t=this.d.qvel;for(let e of this.debris){if(e.settled)continue;let n=e.c,r=e.grounded&&!e.touching;for(let s=0;s<8;s++)if(ui(t[n+s])>(s<3?.06:.16)){r=!1;break}r?(e.stillSince??=this.t,this.t-e.stillSince>=.35&&(e.settled=!0)):e.stillSince=null}}collision(t,e,n,r,s=!1){let a=t-this.hullGeom-2,l={leg:a<0?-1:this.active[Math.floor(a/6)],part:a<0?"hull":Px[a%6],id:e,kind:n,reason:r,time:this.t};n==="debris"&&(this.debrisStrike??=l),n==="walker"&&(this.selfStrike??=l),!s&&(this.strike??=l,this.fault=this.strike.reason)}contact(t,e){let n=t.geom1,r=t.geom2,s=n>=this.hullGeom&&n<this.bgeom,a=s?n:r,l=s?r:n;if(a<this.hullGeom||a>=this.bgeom){if(!this.debris.length)return;let x=n>=this.bgeom?this.debris[Math.floor((n-this.bgeom)/6)]:null,b=r>=this.bgeom?this.debris[Math.floor((r-this.bgeom)/6)]:null;x&&(r<this.hullGeom||b?.settled)&&t.frame[2]<-.25&&(x.grounded=!0),b&&(n<this.hullGeom||x?.settled)&&t.frame[2]>.25&&(b.grounded=!0);return}if(l>=this.bgeom){let x=this.debris[Math.floor((l-this.bgeom)/6)];return x.touching=!0,this.collision(a,l,"debris","Debris strike",!x.settled)}if(l>=this.hullGeom)return this.collision(a,l,"walker","Leg collision");let u=l===0?"ground":this.world.surfaceKinds?.[l]||"solid",h=this.pad[a];if(h<0)return this.collision(a,l,u,"Body strike");let d=s?-t.frame[2]:t.frame[2];if(u==="ground"){if(d<.75&&ui(t.dist)<1e-12)return;this.groundMask|=1<<h,d>=.75&&(this.soleMask|=1<<h)}else{if(this.obstacleMask|=1<<h,!Rx.has(u))return this.collision(a,l,u,"Unsafe footing");let[x,b,y]=this.fit[h],_=l*3,w=this.d.geom_xpos,E=this.m.geom_size,S=w[_+2]+E[_+2];if(d<.999||ui(y-xe-S)>.023)return this.collision(a,l,u,"Pad side strike");if(pr(E[_]-ui(w[_]-x),E[_+1]-ui(w[_+1]-b))<xe+.04)return this.collision(a,l,u,"Pad at edge");if(this.t===0&&!this.survey&&ui(t.dist)<1e-9)return;let A=this.survey?.patchAt(x,b,xe+.025);if(!A||A.id!==l||ui(A.z-S)>.001||!this.crossing?.allowed?.has(A))return this.collision(a,l,u,"Unverified footing")}this.contacts|=1<<h,this.M.mj_contactForce(this.m,this.d,e,this.buf);let f=this.buf.GetView(),p=t.frame,g=f[0]*p[2]+f[1]*p[5]+f[2]*p[8];this.fz[h]+=s?-g:g}read(){let{q:t,v:e,d:n,active:r}=this,s=n.qpos,a=n.qvel,l=n.geom_xpos;for(let h=0;h<7;h++)t[h]=s[h];for(let h=0;h<6;h++)e[h]=a[h];let u=1/0;for(let h=0;h<r.length;h++){let d=r[h],f=3*(this.hullGeom+7+6*h),p=this.fit[d];p[0]=l[f],p[1]=l[f+1],p[2]=l[f+2];for(let g=0;g<4;g++)t[7+4*d+g]=s[7+4*h+g],e[6+4*d+g]=a[6+4*h+g];u=pr(u,Ro(t,7+4*d))}this.jointMargin=u,this.jointViolation=Eo(this.jointViolation,-u),this.contacts=this.obstacleMask=this.groundMask=this.soleMask=0,this.fz.fill(0),this.strike=this.debrisStrike=this.selfStrike=null;for(let h of this.debris)h.grounded=h.touching=!1;if(n.ncon){let h=n.contact;try{for(let f=0;f<n.ncon;f++){let p=h.get(f);try{this.contact(p,f)}finally{p.delete()}}}finally{h.delete()}let d=this.groundMask&~this.soleMask;for(let f=0;f<r.length;f++){let p=r[f];d>>p&1?(this.collision(this.hullGeom+7+6*f,0,"ground","Pad side strike"),this.contacts&=~(1<<p),this.fz[p]=0):this.fz[p]=Eo(0,this.fz[p])}}if(this.debris.length){this.updateDebris();let h=n.xpos,d=n.xquat;for(let f of this.debris)for(let p=0;p<3;p++){let g=f.root+p,x=f.links[p];for(let b=0;b<3;b++)x.pos[b]=h[3*g+b];for(let b=0;b<4;b++)x.quat[b]=d[4*g+b]}}}physics(){let{M:t,m:e,d:n,q:r,active:s}=this;t.mj_step(e,n),t.mj_rnePostConstraint(e,n);let a=n.qpos,l=n.actuator_force,u=0,h=0,d=0;for(let p=0;p<s.length;p++)for(let g=0;g<4;g++){let x=s[p],b=l[4*p+g],y=b*(a[7+4*p+g]-r[7+4*x+g]);y>0?u+=y:h-=y,d+=b*b}if(this.absPower=(u+h)/ie,this.workPositive+=u,this.workNegative+=h,this.torque2Integral+=d*ie,this.t+=ie,this.read(),this.jointMargin<0&&(this.violationTime+=ie),this.crossing||this.stride){let p=0,g=0;for(let x of s)this.fz[x]>40&&(g+=this.fit[x][2]-xe,p++);p>=2&&(this.supportDatum=g/p)}else this.supportDatum=void 0;let f=r[2]-(this.supportDatum??this.height(r[0],r[1]));ui(n.time-this.t)>1e-6||!Number.isFinite(f)?this.fault="Solver reset":this.strike?this.fault=this.strike.reason:f<Math.max(.64,this.hipHeight+this.extra-1.25)||f>this.hipHeight+this.extra+1.25?this.fault="Height limit":r[4]**2+r[5]**2>.0669872981&&(this.fault="Tilt limit")}destroy(){this.d?.delete(),this.m?.delete(),this.buf?.delete(),this.d=this.m=this.buf=null}};function di(i,t,e,n,r,s=0){let a=xe-n;if(a<=3.14)return fi(i,t,e,n,r,s);let l=t*Ao[i]+e*Co[i]-Ui,u=e*Ao[i]-t*Co[i],h=tu(l*l+u*u);fi(i,t,e,n,r,s);let d=ee((a-3.14)/1.15,0,1),f=d*d*(3-2*d),p=r[s+1],g=p+f*(Eo(-.515,-.49+.53*(4.77-a))-p),x=h-Fn*Yr(g),b=n-Fn*$r(g),y=(x*x+b*b-Dn*Dn-pn*pn)/(2*Dn*pn),_=-ep(ee(y,-.998,.998)),w=Ss(b,x)-Ss(pn*$r(_),Dn+pn*Yr(_));return r[s+1]=g,r[s+2]=w-g,r[s+3]=_,pr(1-ui(y),.95-ui(r[s]))}var ip={pairs:.95,ripple:.9,wave:.45,crawl:.4},jr=i=>Object.hasOwn(ip,i),Ki=i=>i==="climb"||i==="precise",Po=i=>jr(i)?ip[i]:i==="climb"?.7:i==="precise"?.35:i==="strider"?1.5:1/0,rc=(i,t=1/i.length)=>{let e=Array(8).fill(0);return i.forEach((n,r)=>e[n]=t*r),e},cT={climb:"Step over",precise:"Careful climb",pairs:"Classic pairs",ripple:"Classic ripple",wave:"Classic wave",crawl:"Classic crawl",stride:"Long stride",run:"Run",gallop:"Gallop",trot:"Diagonal trot",strider:"Tripod stride",bound:"Short bound"},rp=(i,t,e)=>i==="bound"&&(t>=6||t>=4&&e.hipHeight>3.5)&&e.assist&&!e.reference;function iu(i,t,e,n,r={}){if(r.hipHeight>3.5&&t>=4&&!jr(i)&&!Ki(i))return i==="gallop"?[1.2,.48,.145,.025,1,.355]:i==="run"||i==="bound"?[1.11,.47,.135,.03,2,.135]:[1.32,.55,.155,.018,2,.14];let s=ee(4.22/Math.max(.2,e),.78,1);if(rp(i,t,r))return[.85,.46,.14,.025,2,.23];if(i==="run"&&t===4&&r.assist&&!r.reference&&n&&(n&15)===n>>4)return[1,.47,.15,.025/.65,2,.135];if(r.assist&&r.hipHeight===Bn&&i==="run"&&t>=6)return[.9108*s,.405,t===7?.32:.14,t===7?.06:.03,2,.135];if(r.assist&&r.hipHeight===Bn&&i==="gallop"&&(n===189||t===8))return[.846*s,.4,.14,.03,1,.355];if(t<=5&&(i==="pairs"||i==="ripple"))return[1.72,.807,.105,0,1,.3];switch(i){case"climb":if(t===8)return[2.6,.54,.18,0,1,.3];case"precise":return[5,.77,.18,0,1,.3];case"pairs":return[1.86,.753,.115,0,1,.3];case"ripple":return[1.86,.764,.105,0,1,.3];case"wave":return[3.52,.876,.082,0,1,.3];case"crawl":return[3.68,.89,.07,0,1,.3];case"strider":return[1.5,.69,.11,0,3,.17];case"swing":return[1.26,.69,.19,.05,3,.19];case"stride":return[1.24,.47,.115,.02/(t<=4?.65:1),2,.14];case"trot":return[1.02,.485,.11,.02/(t<=4?.65:1),2,.135];case"gallop":return[.846*s,.4,.32,.145,1,.355];case"bound":return[.5432,.46,.12,.114,2,.135];default:return[.9108*s,.405,.32,.114,2,.135]}}function Ix(i,t){return(i?[0,.5,0,.5,0,.5,0,.5]:[0,.5,.25,.75,0,.5,.25,.75]).map(n=>(1+n+.012-t)%1)}function sp(i,t,e,n,r={}){let s=cn(i),a=s.length,l=t.travel,[u,h,d,f,p,g]=iu(e,a,n,i,r);a<=4?f*=.65:a===5&&(f*=.85),u=r.T??u,d=r.lift??d,f=r.amp??f,h=r.duty??h;let x=[],b=(y,_,w=0,E=1,S=0)=>x.push({name:y,phase:_,duty:ee(h+w,.29,.94),T:u*E,lift:d,amp:f,freq:p,mid:g,penalty:S});if(a<3)return[{name:"Hold",phase:Array(8).fill(0),duty:1,T:.64,lift:0,amp:0,freq:1,mid:0,penalty:0}];if(Ki(e)){let y=e==="climb"&&a===8;b(y?"High step \xB7 fours":"High step \xB7 pairs",Ix(y,h))}else if(e==="pairs"&&a>5)b("Opposite pairs",[0,.5,.25,.75,0,.5,.25,.75]);else if(e==="wave")b("Single wave",rc(s));else if(e==="ripple"||e==="crawl"||e==="pairs"){let y=Math.ceil(a/2),_=[];for(let w=0;w<y;w++)_.push(s[w]),w+y<a&&_.push(s[w+y]);b(e==="crawl"?"Crawl and settle":e==="pairs"?"Split pairs":"Staggered ripple",rc(_))}else if(e==="strider"&&a===3){let y=s.findIndex(w=>i>>(w+3)%8&1&&i>>(w+5)%8&1),_=(Math.max(0,y)+2)%3;b("Rolling tripod",rc(s.slice(_).concat(s.slice(0,_))))}else if(rp(e,a,r)){let y=s.filter(w=>l[w][0]>Math.abs(l[w][1])),_=a===6&&y.length===2?y:s.filter(w=>l[w][0]>=0);b("Fore\u2013aft bound",l.map((w,E)=>_.includes(E)?.5:0))}else if(e==="bound")b("Synchronous",Array(8).fill(0));else if(e==="gallop"){let y=s.slice().sort((E,S)=>l[E][0]-l[S][0]),_=r.assist&&r.hipHeight===Bn&&i===189,w=y.slice(_?-2:Math.floor(a/2));for(let E of[!1,!0])for(let S of[!0,!1]){let A=Array(8).fill(0);for(let L of s){let I=w.includes(L),R=l[L][1]>0===(I||!E?S:!S);A[L]=I?R?.445:.315:R?.14:0}let C=Math.min(...s.map(L=>A[L]));for(let L of s)A[L]-=C;b((E?"Rotary":"Transverse")+(S?" L":" R"),A,0,1,E?.025:0)}}else if(e==="swing"||a===3){for(let[y,_]of[s,[s[0],...s.slice(1).reverse()]].entries())b(y?"Reverse arc":"Forward arc",rc(_),0,1,.02*y);e!=="swing"&&b("Synchronous",Array(8).fill(0),0,1,.05)}else{let y=[];for(let w=1;w<i;w++){if((i&w)!==w||!(w>>s[0]&1)||Math.abs(a-2*cn(w).length)>1)continue;let E=0;for(let S of[w,i^w]){let A=0,C=0,L=cn(S);for(let I of L)A+=l[I][0],C+=l[I][1];E+=(A*A+C*C)/L.length**2}y.push({m:w,cost:E})}let _=y.sort((w,E)=>w.cost-E.cost);for(let w=0;w<Math.min(2,_.length);w++){let E=Array.from({length:8},(S,A)=>_[w].m>>A&1?0:.5);w===1&&_[w].cost>_[0].cost+1.4||(b(a===4?"Diagonal A\u2013B":e==="stride"?"Long exchange":"Alternating",E,0,1,w*.025),a===4&&b("Diagonal B\u2013A",E.map(S=>.5-S),0,1,.005),e!=="trot"&&b("Extended stance",E,.055,.96,.025))}}return x}var{cos:Qi,sin:tr,min:ln,max:hn,abs:mr,hypot:su,atan2:Dx,ceil:op,PI:Fx}=Math,Lx=i=>Dx(tr(i),Qi(i)),pi=(i,t,e)=>i+(t-i)*e,Ux=i=>i*i*i*(10+i*(-15+6*i)),ru=["upper link","middle link","shin","pad"],ap=[.069,.055,.025,xe],Nx=(i,t)=>su(t[0]-i[0],t[1]-i[1]);function sc(i,t,e,n,r=n){let s=0,a=1;for(let l=0;l<3;l++){let u=l===2?r:n,h=e.lo[l]-u,d=e.hi[l]+u,f=i[l],p=t[l]-f;if(mr(p)<1e-9){if(f<h||f>d)return!1;continue}let g=(h-f)/p,x=(d-f)/p;if(s=hn(s,ln(g,x)),a=ln(a,hn(g,x)),s>a)return!1}return!0}function ou(i,t,e,n,r){let s=Ke[i]+e,a=s+n[0],l=Qi(a),u=tr(a),h=[t[0]+Ui*Qi(s),t[1]+Ui*tr(s),t[2]],d=(g,x,b)=>[g[0]+x*Qi(b)*l,g[1]+x*Qi(b)*u,g[2]+x*tr(b)],f=d(h,Fn,n[1]),p=d(f,Dn,n[1]+n[2]);return[h,f,p,d(p,pn-.06,n[1]+n[2]+n[3]),r]}var cp=(i,t)=>({id:i.id,kind:i.kind,lo:[i.x0,i.y0,i.z0-.18],hi:[i.x1,i.y1,t?.z??i.z1+.14],top:t}),lp=class{constructor(t){this.map=t,this.boxes=[],this.issue=null,this.avoided=0}scan(t){let e=this.map;this.boxes=[],this.issue=null;let n=new Map(e.patches.map(r=>[r.id,r]));for(let r of e.volumes.values()){if(r.x1<t.q[0]-27||r.x0>t.q[0]+27||r.y1<t.q[1]-27||r.y0>t.q[1]+27)continue;let s=cp(r,n.get(r.id));s.top&&(s.lo[2]=ln(s.lo[2],e.height(r.x0,r.y0)-.1)),this.boxes.push(s)}this.loose=[],this.fallen=[];for(let r of e.scatter.values()){let s=cp(r);s.hi[2]=r.z1+.035,this.fallen.push(s),r.settled&&(this.loose.push(s),s.hi[2]>e.height(r.x0,r.y0)+.48&&this.boxes.push(s))}this.crossing=t.crossing}region(t,e=5.5){let n=t[0],r=t[1];return this.boxes.filter(s=>s.lo[0]<n+e&&s.hi[0]>n-e&&s.lo[1]<r+e&&s.hi[1]>r-e)}hit(t,e,n,r=null){let s=e[4];for(let a of n){let[l,u,h]=a.lo,[d,f,p]=a.hi,g=a.id<0,x=g?.037:a.top?.055:.135,b=a.top&&this.crossing?.allowed.has(a.top);for(let y=0;y<4;y++){let _=e[y===3?4:y],w=e[y+1],E=ap[y]+x;if(ln(_[0],w[0])>d+E||hn(_[0],w[0])<l-E||ln(_[1],w[1])>f+E||hn(_[1],w[1])<u-E||ln(_[2],w[2])>p+E||hn(_[2],w[2])<h-E)continue;let S=b&&y>=2?y===3?xe+.018:.043:E;if(sc(_,w,a,E,S)&&!(y===3&&b&&s[2]>=p+xe-.012&&this.map.patchAt(s[0],s[1],.095)===a.top))return{leg:t,part:ru[y],box:a}}if(r)for(let y=0;y<3;y++){let _=r[y],w=r[y+1],E=e[y],S=e[y+1],A=ap[y]+.04;if(ln(_[0],w[0],E[0],S[0])>d+A||hn(_[0],w[0],E[0],S[0])<l-A||ln(_[1],w[1],E[1],S[1])>f+A||hn(_[1],w[1],E[1],S[1])<u-A||ln(_[2],w[2],E[2],S[2])>p+A||hn(_[2],w[2],E[2],S[2])<h-A)continue;let C=hn(mr(_[0]-E[0]),mr(_[1]-E[1]),mr(_[2]-E[2]),mr(w[0]-S[0]),mr(w[1]-S[1]),mr(w[2]-S[2])),L=op(C/.08);for(let I=1;I<L;I++){let R=I/L,P=[pi(_[0],E[0],R),pi(_[1],E[1],R),pi(_[2],E[2],R)],B=[pi(w[0],S[0],R),pi(w[1],S[1],R),pi(w[2],S[2],R)];if(sc(P,B,a,A))return{leg:t,part:ru[y],box:a}}}if(r)for(let y=0;y<5;y++){let _=r[y],w=e[y],E=[.07,.07,.054,.026,xe][y];if(!(ln(_[2],w[2])>p+E+.026||!sc(_,w,a,E+.03,E+.012))&&!(y===4&&b&&ln(_[2],w[2])>=p+xe-.012&&this.map.patchAt(_[0],_[1],.095)===a.top&&this.map.patchAt(w[0],w[1],.095)===a.top))return{leg:t,part:ru[ln(y,3)],box:a}}}return null}flight(t,e,n){let r=this.region(t.q),s=this.loose||[];if(this.fallen.length){let h=t.q[0]-t.X,d=t.q[1]-t.Y,f=n.from[0]+h,p=n.from[1]+d,g=n.end[0]-n.from[0],x=n.end[1]-n.from[1];for(let b of this.fallen){let y=.5*(b.lo[0]+b.hi[0])-f,_=.5*(b.lo[1]+b.hi[1])-p,w=ee((g*y+x*_)/hn(1e-4,g*g+x*x),0,1);if((y-w*g)**2+(_-w*x)**2<.34**2&&b.hi[2]<hn(n.from[2],n.end[2])+.5){let E=t.active?.length===3&&t.mode==="bound";n.lift=hn(n.lift,E?.31:.23);break}}}if(!s.length)return this.testFlight(t,e,n,r);let a=r.concat(s),l=this.testFlight(t,e,n,a);if(!l||l.box.id>0)return l;let u=n.lift;for(let h of[u+.12,u+.24])if(n.lift=h,l=this.testFlight(t,e,n,a),!l)return null;return n.lift=u,l}testFlight(t,e,n,r){if(!r.length)return null;let s=null,a=t.q[0]-t.X,l=t.q[1]-t.Y;for(let u=0;u<=20;u++){let h=u/20,d=n.dur*h,f=hp(n,h);f[0]+=a,f[1]+=l;let p=[t.q[0]+d*t.vx,t.q[1]+d*t.vy,t.zbase],g=up(e,f,p,t.ang+d*t.rotSpeed,t.stride||t.hipHeight>He),x=this.hit(e,g,r,s);if(x)return x;s=g}return null}predict(t,e,n,r){if(!this.boxes.length||e.length<2||!t.p||!t.active.length)return null;let s=t.p,a=s.T*(1-s.duty),l=ln(t.cap,r),[u,h]=t.q;if(l<.01&&su(t.vx,t.vy)<.1&&mr(t.rotSpeed)<.01)return null;let d=hn(.18,l,su(t.vx,t.vy)),f=ln(15,hn(4.6,d*d/2.9+2.9)),p=ln(5.5,hn(1.4,f/d)),g=this.region(t.q,f+5.7);if(!g.length)return null;let x=S=>t.ang+ee(Lx((t.aimYaw??t.heading)-t.ang),-.39*S,.39*S),b=S=>{let A=l*S,C=ln(.26,S)*hn(0,1-S*.55);for(let L=1;L<e.length;L++){let I=e[L-1],R=e[L],P=Nx(I,R);if(A<=P&&P>1e-6)return[pi(I[0],R[0],A/P)+C*(t.vx-l*Qi(n)),pi(I[1],R[1],A/P)+C*(t.vy-l*tr(n))];A-=P}return e.at(-1).slice()},y=[],_=[],w=[u-t.X,h-t.Y];for(let S of t.active){let A=t.air[S],C=(s.phase[S]+s.duty-t.phase+1)%1*s.T;C>s.T-.0021&&!A&&(C=0);let L=I=>[I[0]+w[0],I[1]+w[1],I[2]];A&&(A={...A,start:A.start-t.t,from:L(A.from),end:L(A.end)},C<A.start+A.dur&&(C+=s.T)),y[S]={foot:t.fit[S].slice(),lift:C,a:A}}let E=op(p/ln(.085,hn(.023,a/8)));for(let S=0;S<=E;S++){let A=p*S/E,C=b(A),L=x(A);C[2]=S===0?t.q[2]:(t.hipHeight??He)+(t.extra||0)+this.map.height(C[0],C[1]);let I=g.filter(R=>R.lo[0]<C[0]+5.5&&R.hi[0]>C[0]-5.5&&R.lo[1]<C[1]+5.5&&R.hi[1]>C[1]-5.5);for(let R of I)if(sc(C,C,R,.5,.43))return{leg:-1,part:"hull",box:R,body:C,t:A};for(let R of t.active){let P=y[R];if(P.a&&A>=P.a.start+P.a.dur&&(P.foot=P.a.end,P.a=null),!P.a&&A>=P.lift){let W=P.lift+a+.5*s.T*s.duty,$=x(W),q=t.pose.body[R],Y=b(W),X=Y[0]+q[0]*Qi($)-q[1]*tr($),j=Y[1]+q[1]*Qi($)+q[0]*tr($);P.a={from:P.foot,end:[X,j,this.map.height(X,j)+xe],start:P.lift,dur:a,tripod:!!t.stride,lift:s.lift},P.lift+=s.T}if(!I.length){_[R]=null;continue}let B=P.a?hp(P.a,ee((A-P.a.start)/P.a.dur,0,1)):P.foot,U=up(R,B,C,L,t.stride||t.hipHeight>He),G=this.hit(R,U,I,_[R]);if(G)return{...G,body:C,t:A};_[R]=U}}return null}};function hp(i,t){let e=Ux(t);return[pi(i.from[0],i.end[0],e),pi(i.from[1],i.end[1],e),pi(i.from[2],i.end[2],e)+i.lift*(i.tripod?64*(t*(1-t))**3:tr(Fx*t)**2)]}function up(i,t,e,n,r){let s=t[0]-e[0],a=t[1]-e[1],l=Qi(n),u=tr(n),h=[];return(r?di:fi)(i,s*l+a*u,a*l-s*u,t[2]-e[2],h),ou(i,e,n,h,t)}var{sin:ei,cos:zn,min:er,max:Ni,abs:Io,ceil:pT,hypot:pp,floor:Es,atan2:ac}=Math,ws=(i,t)=>pp(t[0]-i[0],t[1]-i[1]),au=i=>(i=ee(i,0,1),i*i*i*(10+i*(-15+6*i))),Ox=i=>ac(ei(i),zn(i)),oc=1.53,mp=[[0,0]];for(let i of[.15,.29,.44,.62,.82,1.02])for(let t=0;t<12;t++)mp.push([i*zn(t*Math.PI/6),i*ei(t*Math.PI/6)]);function Do(i,t,e){let{from:n,end:r,peak:s}=i,a=s-n[2],l=s-r[2],u=a>.36,h=l>.36,d=au((t-(u?.26:.04))/(1-(u?.26:.04)-(h?.26:.04)));return e[0]=n[0]+d*(r[0]-n[0]),e[1]=n[1]+d*(r[1]-n[1]),e[2]=s-a*(1-au(t/(u?.49:.51)))-l*au((t-(h?.51:.49))/(h?.49:.51)),e}var fp=(i,t,e)=>Es((t-i.origin)/i.cell)+i.size*Es((e-(i.originY??i.origin))/i.cell);function kx(i,t){return pp(Ni(0,i.x0-t.x1,t.x0-i.x1),Ni(0,i.y0-t.y1,t.y0-i.y1))<.7}var dp=class{constructor(t){this.map=t,this.passable=new Uint8Array(t.size**2),this.preview=[],this.next=[],this.reason="",this.status="Surveying"}surfaces(t,e){this.clearance=t.clearance;let n=this.map,r=n.size,s=n.cell,{origin:a,originY:l=a}=n,u=n.patches.filter(p=>er(p.x1-p.x0,p.y1-p.y0)>.44),h=new Set;for(let p of u){let g=n.height((p.x0+p.x1)*.5,(p.y0+p.y1)*.5);(t.tick===0&&t.active.filter(b=>{let y=t.fit[b];return Io(y[2]-xe-p.z)<.01&&n.patchAt(y[0],y[1],.12)===p}).length>=3||Io(p.z-g)<=oc||t.active.some(b=>t.fz[b]>40&&n.patchAt(...t.fit[b].slice(0,2),.04)===p))&&h.add(p)}let d=!0;for(;d;){d=!1;for(let p of u)if(!h.has(p)){for(let g of h)if(Io(p.z-g.z)<=oc&&kx(p,g)){h.add(p),d=!0;break}}}this.allowed=h,this.nearby=u.filter(p=>p.x1>t.q[0]-25&&p.x0<t.q[0]+25&&p.y1>t.q[1]-25&&p.y0<t.q[1]+25);let f=e.passable=this.passable;f.fill(0);for(let p of h){let g=Ni(0,Es((p.x0-a-.51)/s)),x=er(r-1,Es((p.x1-a+.51)/s));for(let b=Ni(0,Es((p.y0-l-.51)/s)),y=er(r-1,Es((p.y1-l+.51)/s));b<=y;b++)for(let _=g+b*r;_<=x+b*r;_++)n.rigid[_]&&n.top[_]<=p.z+.02&&!n.transient[_]&&(f[_]=1)}}check(t,e,n,r,s=null){let a=e[0]-n[0],l=e[1]-n[1],u=zn(r),h=ei(r),d=[];if(fi(t,u*a+h*l,u*l-h*a,e[2]-n[2],d)<.045||Ro(d)<.07)return!1;if(this.clearance){let y=ou(t,n,r,d,e.slice()),_=this.clearance.hit(t,y,this.local,s?.prev);if(s&&(s.prev=y),_)return this.lastHit=_,!1}let f=Ke[t]+r+d[0],p=d[1]+d[2]+d[3],g=-ei(p)*pn,x=-zn(p)*pn*zn(f),b=-zn(p)*pn*ei(f);for(let y of this.nearby){if(y.z<e[2]-.024)continue;let _=ee((y.z+.04-e[2])/g,0,1);for(let w=0;w<=4;w++){let E=e[0]+x*_*w*.25,S=e[1]+b*_*w*.25;if(E>=y.x0-.055&&E<=y.x1+.055&&S>=y.y0-.055&&S<=y.y1+.055)return!1}}return!0}choose(t,e,n,r,s,a,l,u){let h=this.map,d=[],f=[],p=null,g=1/0;for(let[x,b]of mp){let y=x*x+b*b;if(y>g+.02)break;let _=n[0]+x,w=n[1]+b,E=fp(h,_,w),S=h.patchAt(_,w,.155),A;if(S&&this.allowed.has(S))A=S.z;else if(h.terrain[E]&&!h.blocked(_,w,.165))A=h.height(_,w);else continue;let C=[_,w,A+xe];if(Io(C[2]-e[2])>oc||ws(e,C)>2.98||!this.check(t,C,a,l+u)||!this.check(t,C,s,l+u))continue;let L=Ni(e[2],C[2])+.165;for(let U=1;U<14;U++){let G=U/14,W=e[0]+G*(_-e[0]),$=e[1]+G*(w-e[1]),q=fp(h,W,$);if(h.occupied[q]&&!this.passable[q]){L=1/0;break}h.terrain[q]&&(L=Ni(L,h.z[q]+xe+.115)),h.occupied[q]&&(L=Ni(L,h.top[q]+xe+.135))}if(L-er(C[2],e[2])>oc+.2)continue;let I={from:e,end:C,peak:L},R=!0,P={};for(let U=0;U<=16;U++){let G=U/16;Do(I,G,f);for(let W=0;W<3;W++)d[W]=r[W]+(s[W]-r[W])*G;if(!this.check(t,f,d,l+G*u,P)){R=!1;break}}if(!R)continue;let B=y+.008*Io(A+xe-e[2])+.04*Ni(0,ws(e,C)-1.95)**2;B<g&&(p={i:t,from:e,to:C,peak:L,raised:!!S,kind:S?.kind,id:S?.id},g=B)}return p}forecast(t,e,n){let{p:r,active:s,phase:a}=t,l=r.T,u=l*(1-r.duty);this.preview=[],this.next=[],this.reason="",this.distance=0;let h=t.mode==="climb"&&t.mask===255,d=er(n,h?.7:.35);if(this.status="Flat approach",this.speed=d,s.length<6){this.status=this.reason="Need 6 legs",this.speed=0;return}if(e.length<2||d<.01){this.speed=0,this.status="Holding";return}let f=[],p=t.q[0]-t.X,g=t.q[1]-t.Y,x=t.dest.map((E,S)=>{let A=t.air[S]?.end||E;return[A[0]+p,A[1]+g,A[2]]}),b=E=>t.ang+ee(Ox(t.heading-t.ang),-.22*E,.22*E),y=E=>{let S=d*E;for(let A=1;A<e.length;A++){let C=e[A-1],L=e[A],I=ws(C,L);if(I>=S&&I>1e-6)return[C[0]+S*(L[0]-C[0])/I,C[1]+S*(L[1]-C[1])/I];S-=I}return[...e.at(-1)]};for(let E of s){let S=(r.phase[E]+r.duty-a+1)%1*l;S>l-.0021&&!t.air[E]&&(S=0),t.air[E]&&S<t.air[E].start+t.air[E].dur-t.t&&(S+=l);for(let A=0;A<9&&A*l*d<13;A++)f.push([S+A*l,E])}f.sort((E,S)=>E[0]-S[0]);let _=()=>s.reduce((E,S)=>E+x[S][2]-xe,0)/s.length;for(let E=0;E<f.length;){let S=f[E][0],A=[],C=S+u,L=C+.5*l*r.duty,I=y(S),R=y(C),P=y(S+l),B=y(L),U=b(L),G=(t.hipHeight??He)+_();this.local=this.clearance?.region(R,7),I.push(G),R.push(G),P.push(G);let W=!0;for(let[q,Y]of[I,y(S+u/2),R])for(let X of this.nearby)q>=X.x0-.46&&q<=X.x1+.46&&Y>=X.y0-.46&&Y<=X.y1+.46&&X.z>G-.52&&(W=!1);let $=new Set;do{let q=f[E++][1],Y=t.pose.body[q],X=[B[0]+zn(U)*Y[0]-ei(U)*Y[1],B[1]+ei(U)*Y[0]+zn(U)*Y[1]],j=this.choose(q,x[q],X,I,R,P,b(S),b(C)-b(S));j?A.push(j):W=!1,$.add(q)}while(E<f.length&&f[E][0]-S<1e-4);if(W){let q=[],Y=A.map(et=>({from:et.from,end:et.to,peak:et.peak}));for(let et=0;et<=8&&W;et++)for(let yt=0;yt<A.length;yt++){let Ut=q[yt]=Do(Y[yt],et/8,q[yt]||[]);for(let pt=0;pt<yt;pt++)ws(q[pt],Ut)<.29&&(W=!1);for(let pt of s)!$.has(pt)&&ws(x[pt],Ut)<.29&&(W=!1)}let X=[];for(let et of s)if(!$.has(et)){let yt=x[et];this.check(et,yt,R,b(C))||(W=!1);for(let Ut of[.25,.5,.75]){let pt=y(S+Ut*u);pt.push(G),this.check(et,yt,pt,b(S+Ut*u))||(W=!1)}X.push(ac(yt[1]-R[1],yt[0]-R[0]))}X.sort((et,yt)=>et-yt),Ni(...X.map((et,yt)=>(X[yt+1]??X[0]+2*Math.PI)-et))>Math.PI-.03&&(W=!1)}if(!W){this.distance=S*d,this.speed=er(d,Math.sqrt(1.8*Ni(0,this.distance-.11))),this.reason=this.speed<.01?"No safe step":"Checking ahead";break}for(let q of A)x[q.i]=q.to,q.time=S,this.next[q.i]??=q,q.path=Array.from({length:17},(Y,X)=>Do({from:q.from,end:q.to,peak:q.peak},X/16,[])),this.preview.push(q);this.distance=C*d}let w=this.preview.slice(0,8);w.some(E=>E.to[2]>E.from[2]+.24)?this.status="Stepping up":w.some(E=>E.to[2]<E.from[2]-.24)?this.status="Stepping down":w.some(E=>E.raised)&&(this.status="On top"),!this.speed&&this.reason&&(this.status=this.reason)}plan(t,e,n,r,s,a){let[l,u]=t.q,h=s,d=r?a.speed:n,f=r?e.route:[[l,u],[l+21*zn(h),u+21*ei(h)]];if(this.forecast(t,f,d),this.rerouted=!1,!this.reason||this.distance>3.15||f.length<2||d<.05||t.active.length<6)return;let p=E=>({preview:this.preview,next:this.next,status:this.status,speed:this.speed,reason:this.reason,distance:this.distance,route:E}),g=p(f),x=ac(f[1][1]-u,f[1][0]-l),b=ws(f[0],f[1]),y=er(d,t.mode==="climb"&&t.mask===255?.7:.35);for(let E of r?[0,.85,-.85,1.7,-1.7]:[0]){let S=f;if(E){if(b<4.7)continue;let A=er(b*.48,3.8),C=[l+A*zn(x)-E*ei(x),u+A*ei(x)+E*zn(x)],L=er(b,A+3),I=[l+L*zn(x)-E*ei(x),u+L*ei(x)+E*zn(x)];if(!e.segment(f[0],C,3.36)||!e.segment(C,I,3.36)||!e.segment(I,f[1],3.36))continue;S=[f[0],C,I,...f.slice(1)]}if(this.forecast(t,S,E?y:y*.69),(this.distance>g.distance+.24||!this.reason&&g.reason)&&(g=p(S)),!g.reason||g.distance>6)break}let{route:_,...w}=g;Object.assign(this,w),_!==f&&(e.route=_,e.status="Foot detour",this.rerouted=!0,e.angle=a.angle=ac(_[1][1]-u,_[1][0]-l)),this.reason&&this.distance<.4&&(this.speed=0),this.speed||(this.status="No safe step")}anchor(t,e){let n=this.next[e];if(!n)return null;let r=[n.to[0]+t.X-t.q[0],n.to[1]+t.Y-t.q[1],n.to[2]];return r.peak=n.peak,r}};var{sin:ki,cos:Xn,sqrt:Rs,acos:Bx,asin:gp,atan2:Oi,min:Hn,max:mn,abs:Ye,PI:Zr}=Math,mi=.32,Lo=2.04,Ts=1.71,_p=2.53,Jr=.052,cu=2*Zr,lc=.95,Vn=Array.from({length:8},(i,t)=>(t+.5)*Zr/4),Gn=Vn.map(Xn),Wn=Vn.map(ki),zx=i=>[0,1,2,3,4,5,6,7].filter(t=>i>>t&1),As=(i,t,e)=>Hn(e,mn(t,i)),Bi=(i,t)=>Rs(i*i+t*t),Cs=i=>i-cu*Math.floor(i/cu+.5),Vx=i=>i*i*i*(10+i*(-15+6*i)),ni=([i,t],e)=>[Xn(e)*i-ki(e)*t,ki(e)*i+Xn(e)*t],lu=(i,t)=>[i*Xn(t),i*ki(t)],vp=(i,t)=>i*i+t*t,cc=()=>new Float64Array(8),Hx=(i,t)=>{if(!Number.isInteger(i)||i<0||i>255)throw Error("Attachment mask outside 0 through 255");let e=zx(i),n=e.length,r=t.course??0,s=t.yaw??r,a=t.duty??(t.mode==="gallop"?.4:.44),l=t.period??(t.mode==="gallop"?.846:.88),u=t.speed??2.4,h=t.stride??Ye(u)*l*a,d=t.height??3.1,f=t.heave??.12,p=t.lift??.18,g=t.reserve??.055;if(!Number.isFinite(r+s+h+a+d+f+p+g)||f<0||h<0||d<=0||a<=0||a>1||p<0||g<0||g>.45)throw Error("Invalid stance envelope");let x=(1-Rs(1-4*Rs((1-a)/30)))/2,b=.5+((1-a)*x-Vx(x))/a;return{active:e,n,mask:i,course:r,yaw:s,stride:h,duty:a,ext:b,height:d,heave:f,lift:p,reserve:g,range:Gx(d,p,f,g)}};function Uo(i,t){if(Jr-t>3.5){let f=[],p=di(0,(i+mi)*Gn[0],(i+mi)*Wn[0],t,f);return{p:f[1],k:f[2],a:f[3],gap:Hn(p,Ro(f))}}let e=As(.07+.52*(i-2.85),-.64,1.1),n=-Rs(_p*_p-e*e),r=i-e,s=t-n,a=(r*r+s*s-Lo*Lo-Ts*Ts)/(2*Lo*Ts),l=-Bx(As(a,-1,1)),u=Oi(s,r)-Oi(Ts*ki(l),Lo+Ts*Xn(l)),h=Oi(n,e)-u-l,d=Hn(u+.6,2.05-u,l+2.95,-.11-l,h+2.8,.75-h);return Ye(a)>1&&(d=Hn(d,1-Ye(a))),{p:u,k:l,a:h,gap:d}}var Fo=new Map;function Gx(i,t,e,n){let r=[i,t,e,n].join("/");if(Fo.has(r))return Fo.get(r);let s=u=>{for(let h=0;h<9;h++)if(Uo(u,Jr-i-e+(t+2*e)*h/8).gap<n+1e-4)return!1;return!0},a=u=>{let h=2.65,d=u;for(let f=0;f<17;f++){let p=.5*(h+d);s(p)?h=p:d=p}return h},l=s(2.65)?[a(.92),a(5.89)]:[1/0,-1/0];return Fo.size>40&&Fo.clear(),Fo.set(r,l),l}function Wx(i,t){let e=Lo*Xn(t.p),n=Ts*Xn(t.p+t.k),r=Xn(t.p+t.k+t.a);return((1.75+3.25)*e+3*(e+.5*n)+2.5*(e+n)+2.5*(e+n+1.235*r)+.875*i)/15.625}function yp(i,t,e){let n=0,r=0;for(let s of i){let a=t[s][0]-mi*Gn[s],l=t[s][1]-mi*Wn[s],u=Bi(a,l),h=Wx(u,Uo(u,e))/u;n+=mi*Gn[s]+h*a,r+=mi*Wn[s]+h*l}return[n/(8+i.length),r/(8+i.length)]}function Xx(i){let{active:t,n:e,height:n}=i,r=[],s=cu/e,a=t.reduce((f,p,g)=>f+Vn[p]-g*s,0)/e,l=t.map((f,p)=>a+p*s),u=t.map((f,p)=>e===4?.5*(Vn[f]+Vn[t[(p+2)%4]]+(p>=2?Zr:-Zr)):Vn[f]);function h(f,p,g,x){let b=t.map((A,C)=>Vn[A]+g*((1-x)*u[C]+x*l[C]-Vn[A])),y=Vn.map(A=>lu(3.17,A)),_=cc(),w=cc(),E=0,S=0;for(let A=0;A<4;A++){for(let C=0;C<e;C++){let L=t[C];y[L]=[p*Xn(b[C])+E,p*ki(b[C])+S]}if(g===0)break;[E,S]=yp(t,y,Jr-n)}for(let A of t){let[C,L]=y[A],I=C*Gn[A]+L*Wn[A]-mi,R=L*Gn[A]-C*Wn[A];_[A]=Bi(I,R),w[A]=Oi(R,I)}r.push({name:f,radii:_,angle:w})}if(i.supplied){let f=cc(),p=cc();for(let g of t){let[x,b]=i.supplied[g],y=x*Gn[g]+b*Wn[g]-mi,_=b*Gn[g]-x*Wn[g];f[g]=Bi(y,_),p[g]=Oi(_,y)}return[{name:"current",radii:f,angle:p}]}let d=n>3.5?2.55:3.17-.04*(8-e);return h("radial",d,0,0),e>=3&&e<8&&(h("spread",d,1,1),h("balanced",d,.68,1),h("moderate",d,.4,1)),e===4&&(h("paired",d,1,0),h("paired wide",n>3.5?2.65:3.3,1,.33),h("paired even",d,1,.58)),r}function qx(i,t,e){let{active:n,range:[r,s],stride:a,ext:l,reserve:u}=i,h=lc-u,d=ki(h),f=Xn(h),p=a*l,g=Xn(e),x=-ki(e),b=Vn.map(S=>lu(3.17,S)),y=1/0,_=1/0,w=0,E=0;for(let S of n){let A=g*Gn[S]+x*Wn[S],C=x*Gn[S]-g*Wn[S],L=t.radii[S],I=Ye(d*A+f*C),R=Ye(d*A-f*C),P=t.angle[S],B=gp(As((p+.018)*I/L,0,1))-h,U=h-gp(As((p+.018)*R/L,0,1)),G=i.supplied?P:B<U?As(P,B,U):0;E+=(G-P)**2;let W=Xn(G)*L,$=ki(G)*L,q=W*A+$*C,Y=W*C-$*A,X=Ye(q);_=Hn(_,lc-Ye(Oi($+p*C,W+p*A)),lc-Ye(Oi($-p*C,W-p*A))),y=Hn(y,(d*W+f*$)/mn(1e-10,I),(d*W-f*$)/mn(1e-10,R)),L<r||L>s?y=-1:(y=Hn(y,Rs(mn(0,s*s-Y*Y))-X),Ye(Y)<r&&(y=Hn(y,X-Rs(r*r-Y*Y)))),b[S]=[(W+mi)*Gn[S]-$*Wn[S],(W+mi)*Wn[S]+$*Gn[S]];let j=Uo(Bi(W-p*A,$-p*C),Jr-i.height),et=Uo(Bi(W+p*A,$+p*C),Jr-i.height),yt=Oi($+p*C,W+p*A)-Oi($-p*C,W-p*A);w+=30*yt**2+240*(et.p-j.p)**2+120*(et.k-j.k)**2+60*(et.a-j.a)**2}return{body:b,maxStride:mn(0,y/l),hip:_,effort:w/mn(1,i.n),retarget:E}}function $x(i,t,[e,n]){if(i.length<3)return 0;let r=i.map(h=>t[h]).sort((h,d)=>h[0]-d[0]||h[1]-d[1]),s=[],a=(h,d)=>{for(;s.length>=d+2;){let f=s[s.length-2],p=s[s.length-1];if((p[0]-f[0])*(h[1]-f[1])-(p[1]-f[1])*(h[0]-f[0])>1e-9)break;s.pop()}s.push(h)};for(let h of r)a(h,0);let l=s.length-1;for(let h=r.length-2;h>=0;h--)a(r[h],l);let u=1/0;for(let h=1;h<s.length;h++){let d=s[h-1],f=s[h],p=f[0]-d[0],g=f[1]-d[1];u=Hn(u,(p*(n-d[1])-g*(e-d[0]))/mn(1e-8,Bi(p,g)))}return u}function Yx(i,t,e){let{stride:n,active:r,n:s,height:a}=i,l=qx(i,t,e),{body:u,maxStride:h,hip:d,effort:f}=l,p=yp(r,u,Jr-a),g=$x(r,u,p),x=u.map(U=>ni(U,e)),[b,y]=ni(p,e),_=10,w=0,E=0,S=0,A=0,C=0;for(let U=0;U<s;U++){let G=r[U],[W,$]=x[G],q=W-b,Y=$-y;if(s===4){let X=r[(U+2)%4],[j,et]=x[X],yt=(j-W)*Y-(et-$)*q,Ut=mn(.01,Bi(j-W,et-$));A=mn(A,Ye(yt)/Ut),C+=vp(q+j-b,Y+et-y)/16,S+=vp(Ye(q)-2.28,Ye(Y)-1.9)/4,E|=1<<(q>0?1:0)+(Y>0?2:0)}if(s===3){let[X,j]=x[r[(U+1)%s]];w+=Ye(j-$)/mn(.01,Bi(X-W,j-$))}for(let X=0;X<U;X++){let[j,et]=x[r[X]],yt=Ye($-et),Ut=Ye(W-j);_=Hn(_,Bi(yt,mn(0,Ut-2*n*i.ext)))}}let L=Cs(e+i.course-i.yaw),I=Cs(i.yaw+L),R=i.desiredMargin??(s===4?1.35:s===3?1.08:1.55),P=mn(0,n-h),B=-.072*Ye(L)-.0018*f-.04*l.retarget+.28*Hn(.66,d)+.115*Hn(h-n,1)-1.4*mn(0,R-g)**2-8*mn(0,.26-g)-12*mn(0,.37-_)**2-10*P-4*mn(0,i.reserve-d)-(s===4?3.4*A**2+.7*C+.3*S+(E===15?0:.4):0)+(s===3?.75*w:0);return{yaw:I,offset:Cs(e),turn:L,body:u,travel:x,com:p,margin:g,maxStride:h,clearance:_,lineGap:A,quadrants:s===4&&E===15,effort:f,score:B,template:t.name}}function jx(i,t){let{stride:e,active:n,height:r,lift:s,heave:a,ext:l}=i,u=1/0,h=-1;for(let d of n){let[f,p]=t.body[d],g=Gn[d]*f+Wn[d]*p-mi,x=Gn[d]*p-Wn[d]*f,b=Xn(Vn[d]+t.offset),y=-ki(Vn[d]+t.offset);for(let _=0;_<=16;_++){let w=e*l*(_/8-1),E=g+b*w,S=x+y*w,A=Bi(E,S),C=lc-Ye(Oi(S,E));for(let L=0;L<=8;L++)C=Hn(C,Uo(A,Jr-r-a+(s+2*a)*L/8).gap);C<u&&(u=C,h=d)}}return{minJoint:u,limitingLeg:h}}function xp(i,t={}){let e=Hx(i,t),{active:n,n:r,stride:s,course:a,yaw:l,reserve:u}=e;e.supplied=t.body,e.desiredMargin=t.desiredMargin;let h=Cs(l-a),d=r===4?[1<<n[0]|1<<n[2],1<<n[1]|1<<n[3]]:[];if(r<3){let E=Vn.map(S=>lu(3.17,S));return{mask:i,yaw:Cs(l),course:a,offset:h,turn:0,stride:s,body:E,travel:E.map(S=>ni(S,h)),world:E.map(S=>ni(S,l)),pairs:d,score:0,margin:0,lineGap:0,clearance:0,maxStride:0,minJoint:0,effort:0,feasible:!1,com:[0,0],limitingLeg:-1,ranking:[],template:"hold"}}let f=Xx(e),p=[];function g(E){let S;for(let A of f){let C=Yx(e,A,E);(!S||C.score>S.score)&&(S=C)}p.push(S)}if(g(h),!t.fixed){let E=As(t.steps??24,4,72);for(let S=0;S<E;S++){let A=Cs(S*Zr/E-h);Ye(A)>Zr/2&&(A-=Math.sign(A)*Zr),Ye(A)>1e-7&&g(h+A)}}let x=p[0];p.sort((E,S)=>S.score-E.score);let b=p[0],y=jx(e,b),_=p.map(({yaw:E,offset:S,turn:A,score:C,maxStride:L,margin:I,lineGap:R,clearance:P,effort:B,template:U})=>({yaw:E,offset:S,turn:A,score:C,maxStride:L,margin:I,lineGap:R,clearance:P,effort:B,template:U})),w=y.minJoint>=u-1e-6&&b.margin>.06&&b.clearance>.22&&b.maxStride>=s-1e-5;return{...b,...y,mask:i,course:a,stride:s,pairs:d,world:b.body.map(E=>ni(E,b.yaw)),feasible:w,ranking:_,gain:b.score-x.score}}var{min:Ep,max:Vi,abs:bp,sqrt:hc,PI:Zx}=Math,Sp=2*Zx,gi=9.81,Mp=6,Tp=24,gn=i=>new Float64Array(i),Jx=[3,7,13,40,40,18],Kx=[.45,.48,.45,1,1,.45];var Qx=[0,0,1],Ap=(i,t)=>{if(!Number.isFinite(i))throw new Error("MPC requires finite "+t);return i};function Ps(i,t){if(!i||i.length!==6)throw new Error("MPC expects six "+t);for(let e=0;e<6;e++)Ap(i[e],t)}function zi(i,t){if(!(i>=0&&Number.isFinite(i)))throw new Error("MPC requires nonnegative finite "+t);return i}function t1({p:i,v:t,mass:e,inertia:n,targets:r,contacts:s,h:a=.06,mu:l=.78,cap:u=3200,effort:h=.005,wp:d=Jx,wv:f=Kx,terminal:p=1.5}){let g=r?.length;if(!g||g!==s?.length)throw new Error("MPC requires one target per contact interval");if(!Number.isInteger(g)||g>512)throw new Error("Invalid horizon");if(!(e>0&&a>0&&Number.isFinite(e+a)))throw new Error("Invalid mass or step");if(!n||n.length!==3||!n.every(et=>et>0&&Number.isFinite(et)))throw new Error("Expected three positive world inertias in kg m^2");Ps(i,"initial positions"),Ps(t,"initial velocities"),Ps(d,"position weights"),Ps(f,"velocity weights"),zi(p,"terminal weight"),zi(h,"effort"),zi(u,"force cap"),zi(l,"friction");for(let et=0;et<6;et++)zi(d[et],"position weight"),zi(f[et],"velocity weight");let x=e*gi,b=a*a,y=.5*b,_=x/n[0],w=x/n[1],E=x/n[2],S=gn(12*(g+1)),A=gn(S.length),C=gn(12),L=new Int32Array(8*g),I=new Int32Array(g+1),R=new Uint8Array(g),P=gn(Tp*g),B=gn(P.length),U=gn(8*g),G=gn(U.length),W=gn(U.length),$=gn(U.length),q=gn(3),Y=gn(6);A.set(i,0),A.set(t,6),S.set(i,0),S.set(t,6);let X=0,j=0;for(let et=0;et<g;et++){let yt=(et+1)*12,Ut=r[et];Ps(Ut.p,"positions"),Ps(Ut.v,"velocities"),S.set(Ut.p,yt),S.set(Ut.v,yt+6),S[yt+5]-=Sp*Math.round((S[yt+5]-S[yt-7])/Sp);for(let ot=0;ot<3;ot++)q[ot]=.5*(S[yt-12+ot]+S[yt+ot]);let pt=g-et,It=b*b*(pt*(4*pt*pt-1)/12+(p-1)*(pt-.5)**2),Ot=b*(pt+p-1);for(let ot=0;ot<6;ot++)Y[ot]=It*d[ot]+Ot*f[ot];let it=gi*gi*(Y[0]+Y[1]+Y[2]);for(let ot=0;ot<8;ot++){let ft=s[et][ot];if(!ft)continue;let kt=ft.p??ft,Mt=ft.normal??Qx,dt=8*et+ot,Dt=3*dt,H=zi(ft.fraction??1,"contact fraction");if(H>1)throw new Error("Contact fraction exceeds one");if(U[dt]=zi(ft.cap??u,"force cap")*H/x,!U[dt])continue;G[dt]=zi(ft.mu??l,"friction"),W[dt]=h*zi(ft.cost??1,"load penalty");let ae=hc(Mt[0]**2+Mt[1]**2+Mt[2]**2);if(!(ae>0&&Number.isFinite(ae)))throw new Error("Bad contact normal");for(let ht=0;ht<3;ht++)B[Dt+ht]=Mt[ht]/ae,P[Dt+ht]=Ap(kt[ht]-q[ht],"contact position");let Xt=P[Dt]**2,Zt=P[Dt+1]**2,Ht=P[Dt+2]**2,fe=_*_*Y[3]*(Zt+Ht)+w*w*Y[4]*(Xt+Ht)+E*E*Y[5]*(Xt+Zt);$[dt]=Vi(1e-8,W[dt]+(it+fe)/3),L[X++]=dt,R[et]|=1<<ot}I[et+1]=X,R[et]&&j++}return{N:g,h:a,h2:b,hh:y,mg:x,sx:_,sy:w,sz:E,target:S,state:A,lambda:C,active:L,edge:I,mask:R,r:P,normal:B,C:U,Mu:G,e:W,D:$,total:X,stanceSteps:j,wp:d,wv:f,terminal:p}}function hu(i,t,e){let{N:n,h:r,hh:s,sx:a,sy:l,sz:u,state:h,target:d,lambda:f,active:p,edge:g,r:x,e:b,wp:y,wv:_,terminal:w}=i,E=0;for(let S=0;S<n;S++){let A=0,C=0,L=-1,I=0,R=0,P=0;for(let W=g[S];W<g[S+1];W++){let $=p[W],q=3*$,Y=t[q],X=t[q+1],j=t[q+2],et=x[q],yt=x[q+1],Ut=x[q+2];A+=Y,C+=X,L+=j,I+=yt*j-Ut*X,R+=Ut*Y-et*j,P+=et*X-yt*Y,E+=b[$]*(Y*Y+X*X+j*j)}let B=S*12,U=B+12,G=S+1===n?w:1;f[0]=gi*A,f[1]=gi*C,f[2]=gi*L,f[3]=a*I,f[4]=l*R,f[5]=u*P;for(let W=0;W<Mp;W++){let $=B+W,q=U+W,Y=f[W];h[q]=h[$]+r*h[$+6]+s*Y,h[q+6]=h[$+6]+r*Y;let X=h[q]-d[q],j=h[q+6]-d[q+6];E+=G*(y[W]*X*X+_[W]*j*j)}}if(!e)return .5*E;e.fill(0),f.fill(0);for(let S=n-1;S>=0;S--){let A=12*(S+1),C=S+1===n?w:1;for(let G=0;G<Mp;G++){let W=A+G;f[G]+=C*y[G]*(h[W]-d[W]),f[G+6]+=C*_[G]*(h[W+6]-d[W+6])}let L=gi*(s*f[0]+r*f[6]),I=gi*(s*f[1]+r*f[7]),R=gi*(s*f[2]+r*f[8]),P=a*(s*f[3]+r*f[9]),B=l*(s*f[4]+r*f[10]),U=u*(s*f[5]+r*f[11]);for(let G=g[S];G<g[S+1];G++){let W=p[G],$=3*W,q=x[$],Y=x[$+1],X=x[$+2],j=b[W];e[$]=L+B*X-U*Y+j*t[$],e[$+1]=I+U*q-P*X+j*t[$+1],e[$+2]=R+P*Y-B*q+j*t[$+2]}for(let G=0;G<6;G++)f[G+6]+=r*f[G]}return .5*E}function uu(i,t,e,n,r,s,a,l){let u=s[t],h=s[t+1],d=s[t+2],f=e*u+n*h+r*d,p=e-f*u,g=n-f*h,x=r-f*d,b=hc(p*p+g*g+x*x),y=Ep(l,Vi(0,b<=a*f?f:(f+a*b)/(1+a*a))),_=b>a*y?a*y/b:1;i[t]=u*y+p*_,i[t+1]=h*y+g*_,i[t+2]=d*y+x*_}function wp(i,t,e,n,r){let{active:s,total:a,D:l,normal:u,Mu:h,C:d}=i;for(let f=0;f<a;f++){let p=s[f],g=p*3,x=1/(r*l[p]);uu(n,g,t[g]-x*e[g],t[g+1]-x*e[g+1],t[g+2]-x*e[g+2],u,h[p],d[p])}}function e1(i,t){let{N:e,h:n,mg:r,normal:s,Mu:a,C:l,active:u,total:h,edge:d,stanceSteps:f,target:p}=i,g=gn(i.r.length),x=t&&t.length===g.length?t:null,b=1/(Vi(f,1)*gi*n),y=(p[12*e+6]-p[6])*b,_=(p[12*e+7]-p[7])*b,w=(p[12*e+8]-p[8]+e*n*gi)*b;for(let E=0;E<e;E++)for(let S=d[E];S<d[E+1];S++){let A=u[S],C=3*A,L=1/(d[E+1]-d[E]);x&&Number.isFinite(x[C]+x[C+1]+x[C+2])&&(x[C]||x[C+1]||x[C+2])?uu(g,C,x[C]/r,x[C+1]/r,x[C+2]/r,s,a[A],l[A]):uu(g,C,L*y,L*_,L*w,s,a[A],l[A])}return g}function n1(i,t,e){let{normal:n,Mu:r,C:s,active:a,total:l}=i,u=0;for(let h=0;h<l;h++){let d=a[h],f=3*d,p=e[f],g=e[f+1],x=e[f+2],b=n[f],y=n[f+1],_=n[f+2],w=b*p+y*g+_*x,E=hc((p-w*b)**2+(g-w*y)**2+(x-w*_)**2);u+=p*t[f]+g*t[f+1]+x*t[f+2]-s[d]*Ep(0,w-r[d]*E)}return Vi(0,u)}function Cp(i){let t=t1(i),{N:e,total:n,active:r,D:s}=t,a=e*Tp,l=i.iterations??24;if(!Number.isInteger(l)||l<0||l>5e4)throw new Error("Invalid iteration count");let u=e1(t,i.warm),h=gn(a),d=gn(a),f=gn(a),p=u.slice(),g=gn(a),x=hu(t,u,h),b=Vi(1,n*.9),y=1,_=1,w=0;g.set(h);for(let C=0;n&&C<l;C++){let L=1/0,I=0;for(let G=0;G<14;G++){wp(t,p,g,d,b),L=hu(t,d,f),_++;let W=0,$=0;I=0;for(let q=0;q<n;q++){let Y=r[q],X=Y*3,j=s[Y];for(let et=X;et<X+3;et++){let yt=d[et]-p[et];$+=j*yt*yt,W+=yt*(f[et]-g[et]),I=Vi(I,bp(d[et]-u[et]))}}if(W>b*$+1e-21)b=Vi(b*1.05,1.1*W/$);else if(L>x+1e-12&&y!==1)y=1,p.set(u),g.set(h);else break}if(!(L<=x+1e-11))break;w++;let R=.5*(1+hc(1+4*y*y)),P=(y-1)/R;for(let G=0;G<a;G++)p[G]=d[G]+P*(d[G]-u[G]),g[G]=f[G]+P*(f[G]-h[G]);let B=u;u=d,d=B;let U=h;if(h=f,f=U,x=L,y=R,b=Vi(.05,.88*b),I<1e-11)break}x=hu(t,u,h),_++,wp(t,u,h,d,b);let E=n1(t,u,h)/e,S=0;for(let C=0;C<a;C++)S=Vi(S,bp(d[C]-u[C])),u[C]*=t.mg;let A=x/e;if(!Number.isFinite(A+S+E))throw new Error("Non-finite contact solution");return{forces:u,score:A,res:S,gap:E,lower:Vi(0,A-E),iterations:w,calls:_,gate:t.mask,h:t.h,state:t.state}}var{min:Rp,max:i1}=Math,r1=i=>i-Math.floor(i);function s1(i,t,e,n){if(!t.length)return;let r=9.81,s=i.d.subtree_com,a=i.ax/r,l=i.ay/r,u=t.reduce((x,b)=>x+i.fit[b][2],0)/t.length,h=s[5]-u,d=s[3]-h*a,f=s[4]-h*l,p=t.slice(),g;for(;;){let x=p.length,b=0,y=0;for(let I of p)b+=i.fit[I][0]/x,y+=i.fit[I][1]/x;let _=.01,w=.01,E=0;for(let I of p){let R=i.fit[I][0]-b,P=i.fit[I][1]-y;_+=R*R,E+=R*P,w+=P*P}let S=_*w-E*E,A=((d-b)*w-(f-y)*E)/S,C=((f-y)*_-(d-b)*E)/S;g=p.map(I=>1/x+A*(i.fit[I][0]-b)+C*(i.fit[I][1]-y));let L=Rp(...g);if(L>=0||x===1)break;p.splice(g.indexOf(L),1)}p.forEach((x,b)=>{let y=Rp(3200,i1(0,g[b])*i.mass*r),_=n+3*x;e[_]=y*a,e[_+1]=y*l,e[_+2]=y})}function Pp(i){let t=performance.now(),e=i.p,n=e.T/12,r=new Uint8Array(12),s=new Float64Array(288);for(let a=0;a<12;a++){let l=[];for(let u of i.active){let h=i.air[u],d=h?h.start+h.dur-i.t:0,f=i.moving?r1(e.phase[u]+e.duty-i.phase)*e.T:1/0;i.moving&&!h&&f>e.T-.00201&&(f=0),h&&f<d&&(f+=e.T);let p=a*n;p+1e-8<d||p>=f&&p<f+e.T*(1-e.duty)||(r[a]|=1<<u,l.push(u))}s1(i,l,s,24*a)}i.plan={classic:!0,p:e,gate:r,forces:s,h:n,lead:0,score:0,iterations:0},i.lastMS=performance.now()-t,i.next=i.tick+20,i.reselect=!1,i.solved++}var{sin:Qe,cos:un,atan2:dc,asin:Ip,hypot:Kr,min:Sn,max:Mn,abs:ii,PI:gu,sqrt:RT}=Math,o1=2*gu,fu=i=>i*i*i*(10+i*(-15+6*i)),du=i=>i-Math.floor(i),We=i=>dc(Qe(i),un(i)),Is=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],a1=[12e4,21e4,167e3,1e5],c1=[6e3,14500,10300,5200],pu=i=>dc(2*(i[3]*i[6]+i[4]*i[5]),1-2*(i[5]*i[5]+i[6]*i[6])),mu=i=>new Float64Array(i),No=(i,t,e)=>[i*un(e)-t*Qe(e),i*Qe(e)+t*un(e)],uc=(i,t,e)=>i+ee(t-i,-e,e),l1=()=>0;function Qr(i,t){let e=cn(i).length,n=t.mode||"run",r=t.speed??2.4,[s,a,l,u]=iu(n,e,r,i,t),h=t.course??0,d=t.assist&&t.auto!==!1&&i===189&&!Ki(n),f=t.yaw??0,p=d?f+.5*We(2*(h-f)):f,g={mode:n,speed:r,course:h,yaw:p,fixed:t.auto===!1||d,period:t.T??s,duty:t.duty??a,lift:t.lift??l,height:n==="strider"?He:t.hipHeight??He,heave:t.amp??u};t.assist&&e===5&&n==="stride"&&g.height<=He&&(g.desiredMargin=1.85);let x=xp(i,g);if(n==="strider"&&e===3){let b=x.body.map(([y,_])=>{let w=2.42/Kr(y,_);return[y*w,_*w]});x={...x,body:b,template:"tall tripod",maxStride:3.3},x.world=b.map(y=>ni(y,x.yaw)),x.travel=b.map(y=>ni(y,x.yaw-h))}if(e===3&&n==="bound"&&(t.assist||t.hipHeight>He)&&t.auto!==!1){let b=cn(i),[y,_]=x.com,w=1/0,E=0;for(let S of b){let A=dc(x.body[S][1]-_,x.body[S][0]-y),[C,L]=b.filter(R=>R!==S).map(R=>(x.body[R][0]-y)*un(A)+(x.body[R][1]-_)*Qe(A)),I=ii(C-L)+Mn(C,L)*.25;I<w&&(w=I,E=h-A+(x.margin<.45?gu:0))}x.yaw=We(E),x.world=x.body.map(S=>ni(S,x.yaw)),x.travel=x.body.map(S=>ni(S,x.yaw-h))}return t.basic&&(x.body=Ke.map(b=>[(t.radius||3.17)*un(b),(t.radius||3.17)*Qe(b)]),x.world=x.body.map(b=>ni(b,x.yaw)),x.travel=x.body.map(b=>ni(b,x.yaw-h))),x}var fc=class extends ic{constructor(t,e={}){let n={mode:"run",mask:255,speed:2.4,auto:!0,yaw:0,course:0,...e},r=Qr(n.mask,n);super(t,n.mask,r.body,{...n,course:void 0,yaw:r.yaw}),this.opts=n,this.pose=r,this.course=n.course,this.ground=n.world?.height||l1,this.mode=n.mode,this.target=n.speed,this.tick=0,this.phase=0,this.cycles=0,this.ang=this.heading=r.yaw,this.rotSpeed=0,this.X=this.q[0],this.Y=this.q[1],this.vx=this.vy=this.ax=this.ay=0,this.zbase=this.q[2],this.zvel=0,this.dest=r.world.map(([s,a])=>[s+this.X,a+this.Y,this.ground(s+this.X,a+this.Y)+xe]),this.air=Array(8).fill(null),this.ref=this.q.slice(7),this.rate=mu(32),this.buf2=new t.DoubleBuffer(this.m.nv),this.acc=mu(this.m.nv),this.totalClipped=this.totalOff=this.flights=this.offTicks=this.guards=this.solved=this.iterations=0,this.prevContact=!!this.contacts,this.jmin=1/0,this.breach=0,this.posWork=this.negWork=this.u2=0,this.lastMS=0,this.plan=null,this.afterDrop=0,this.guard=!1,this.load=0,this.setup()}destroy(){this.buf2.delete(),super.destroy()}get actualYaw(){return pu(this.q)}get tilt(){return 2*Ip(Sn(1,Kr(this.q[4],this.q[5])))}setup(){let t=this.opts;this.stairWalk=this.stairAssist&&this.active.length>=6&&["run","gallop"].includes(this.mode),this.choices=sp(this.mask,this.pose,this.stairWalk?"stride":this.mode,this.target,t),this.p=this.choices[t.index||0]||this.choices[0],this.next=0,this.reselect=!0,this.plan=null,this.heading=this.ang+We(this.pose.yaw-this.ang),this.cap=t.guard===!1?6:Sn(6,.94*(this.pose.maxStride||2.1)/(this.p.T*this.p.duty)),jr(this.mode)&&(this.cap=Sn(this.cap,Po(this.mode))),Ki(this.mode)&&(this.cap=Sn(this.cap,this.active.length===8?Po(this.mode):.35)),this.active.length<3&&(this.cap=0)}command(t={}){Object.assign(this.opts,t),this.mode=this.opts.mode,this.target=this.opts.speed,this.course=this.opts.course,this.pose=Qr(this.mask,{...this.opts,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()}release(t){let e=t&this.mask;if(e===this.mask)return;this.build(e),this.buf2.delete(),this.buf2=new this.M.DoubleBuffer(this.m.nv),this.acc=mu(this.m.nv);for(let r=0;r<8;r++)e>>r&1||(this.air[r]=null);this.u.fill(0),this.afterDrop=this.tick,this.prevContact=!!this.contacts,this.offTicks=0;let n={};this.opts.recover&&(this.active.length===3&&(n.mode="bound"),this.active.length===4&&(n.mode="trot")),this.command(n)}detach(t){this.release(this.mask&~(1<<t))}bounce(t,e){let n=t.amp*fu(Sn(1,Kr(this.vx,this.vy)/2.4)),r=o1*t.freq,s=r*(e-t.mid);return[-n*un(s),n*r/t.T*Qe(s)]}legAnchor(t,e,n=0){if(this.crossing){let f=this.crossing.anchor(this,t);if(f)return f;let p=this.dest[t].slice();return p.unsafe=!0,p}let r=this.ang+e*this.rotSpeed,s=this.pose.body[t],a=No(s[0],s[1],r);this.survey?.treads&&(a[0]*=.8,a[1]*=.8);let l=ee(this.target*un(this.course)-this.vx,-ii(this.ax)*e,ii(this.ax)*e),u=ee(this.target*Qe(this.course)-this.vy,-ii(this.ay)*e,ii(this.ay)*e),h=this.X+a[0]+e*(this.vx+.5*l)+un(this.course)*n,d=this.Y+a[1]+e*(this.vy+.5*u)+Qe(this.course)*n;if(this.survey){let f=this.q[0]-this.X,p=this.q[1]-this.Y,[g,x,b,y]=this.survey.foot(h+f,d+p),_=[g-f,x-p,b+xe];return y===!1&&(_.unsafe=!0),_}return[h,d,this.floor(h,d)+xe]}floor(t,e){return this.ground(t+this.q[0]-this.X,e+this.q[1]-this.Y)}solveFor(t,e=0,n=20){let{q:r,v:s,ang:a,phase:l,X:u,Y:h,vx:d,vy:f,ax:p,ay:g,rotSpeed:x}=this,b=t.T/12,y=[],_=[],w=this.moving,E=a+We(pu(r)-a),S=dc(2*(r[3]*r[4]+r[5]*r[6]),1-2*(r[4]**2+r[5]**2)),A=Ip(ee(2*(r[3]*r[5]-r[6]*r[4]),-1,1)),C=No(s[3],s[4],E),L=[u,h,r[2],...No(S,A,E),E],I=[s[0],s[1],s[2],...C,s[5]],R=new Uint8Array(12),P=Array(8);for(let q of this.active){let Y=this.air[q],X=Y?Mn(0,Y.start+Y.dur-this.t):0,j=w?du(t.phase[q]+t.duty-l)*t.T:1/0;Y&&j<X&&(j+=t.T),!Y&&j>=t.T-ie-1e-5&&w&&(j=0);let et=j+t.T*(1-t.duty);P[q]={land:X,lift:j,at:et,now:Y?Y.end:this.dest[q],next:w?this.legAnchor(q,et+t.T*.5*t.duty,e):this.dest[q]}}for(let q=0;q<12;q++){let Y=Array(8).fill(null),X=q*b,j=X+b;for(let Ut of this.active){let{land:pt,lift:It,at:Ot,now:it,next:ot}=P[Ut];if(!q&&(pt>1e-8||It===0))continue;let ft=Mn(0,Sn(It,j)-Mn(X,pt)),kt=Mn(0,j-Mn(X,Ot)),Mt=Sn(1,(ft+kt)/b);if(Mt<1e-6)continue;let dt=ft?it:ot,Dt=Kr(dt[0]-u-X*d,dt[1]-h-X*f);if(Y[Ut]={p:dt,cap:Sn(3200,9400/Mn(2,Dt-.32)),fraction:Mt},this.world.asset&&!this.crossing){let[H,ae]=dt,Xt=ee(5*(this.floor(H+.1,ae)-this.floor(H-.1,ae)),-.5,.5),Zt=ee(5*(this.floor(H,ae+.1)-this.floor(H,ae-.1)),-.5,.5);Y[Ut].normal=[-Xt,-Zt,1]}R[q]|=1<<Ut}let[et,yt]=this.bounce(t,l+j/t.T);y.push(Y),_.push({p:[u+j*d+.5*j*j*p,h+j*f+.5*j*j*g,this.zbase+et+this.zvel*j,0,0,a+j*x],v:[d+j*p,f+j*g,yt+this.zvel,0,0,x]})}let B=[12,12,20],U=this.d,G=this.m;for(let q=2;q<2+3*this.active.length;q++){let Y=U.xipos[3*q]-r[0],X=U.xipos[3*q+1]-r[1],j=U.xipos[3*q+2]-r[2],et=G.body_mass[q];B[0]+=et*(X*X+j*j+.24),B[1]+=et*(Y*Y+j*j+.24),B[2]+=et*(Y*Y+X*X+.24)}let W=Cp({h:b,mass:this.mass,inertia:B,mu:.78,p:L,v:I,contacts:y,targets:_,iterations:n});this.iterations++;let $=P.reduce((q,Y)=>q+(Y?.next?.unsafe?1:0),0);return{...W,h:b,gate:R,lead:e,p:t,misses:$}}optimize(t){if(jr(this.mode)&&this.opts.classicMPC!==!0)return Pp(this);let e=performance.now(),n=null,r=1/0,s=this.reselect&&this.moving&&this.opts.index==null?this.choices:[this.p],a=this.mask|this.mask<<8,l=a&a>>1&a>>2&a>>3;if(this.opts.assist&&this.mode==="stride"&&this.hipHeight===He&&this.cycles>0&&(this.active.length===5&&!l||this.active.length===6&&this.mask!==189)){let h=s.filter(d=>this.active.every(f=>d.phase[f]===this.p.phase[f]));s=h.length?h:[this.p]}let u=ee(.045*((this.v[0]-this.vx)*un(this.course)+(this.v[1]-this.vy)*Qe(this.course)),-.075,.075);for(let h of s)for(let d of t&&!this.crossing&&this.opts.probe!==!1?[0,-.1,.1]:[0]){let f=this.solveFor(h,u+d,this.opts.iterations||24),p=1e4*f.misses+f.score+h.penalty+d*d*.2+(h!==this.p&&this.cycles?.18:0);p<r&&(n=f,r=p)}if(!n)throw Error("No finite force solution");this.plan=n,this.p=n.p,this.next=this.tick+20,this.solved++,this.lastMS=performance.now()-e,this.moving&&(this.reselect=!1)}path(){let t=this.opts,e=this.active.length,n=this.t>=.26&&e>=3,r=We(this.heading-this.ang),s=!this.crossing&&this.clearance?.cap===0,a=!s&&ii(r)>.005&&e>=3,l=n?Sn(this.cap,this.target)*(a?ee(1-.65*ii(r),.25,1):1):0,u=t.accel??2.12,h=l*un(this.course)-this.vx,d=l*Qe(this.course)-this.vy,f=Sn(6,u/Mn(1e-4,Kr(h,d)));this.ax=uc(this.ax,h*f,20*ie),this.ay=uc(this.ay,d*f,20*ie),this.vx+=this.ax*ie,this.vy+=this.ay*ie,this.rotSpeed=n&&!s&&this.crossing?.speed!==0?uc(this.rotSpeed,ee(1.6*r,-.39,.39),ie*1.35):0,this.ang+=this.rotSpeed*ie,this.X+=this.vx*ie,this.Y+=this.vy*ie,this.moving=n&&(a||l>.01||Kr(this.vx,this.vy)>.03),this.crossing&&!this.crossing.speed&&(this.moving=!1);let p=this.q[0],g=this.q[1],x=0;if(this.crossing)for(let b of this.active){let y=this.air[b],_=y?y.from[2]+(y.end[2]-y.from[2])*fu(ee((this.t-y.start)/y.dur,0,1)):this.dest[b][2];x+=(_-xe)/e}else{x=this.ground(p,g)*.42;for(let b of this.active){let y=No(...this.pose.body[b],this.ang);x+=.58*this.ground(p+y[0],g+y[1])/e}}this.zvel=uc(this.zvel,ee((this.hipHeight+this.extra+x-this.zbase)*8,-.85,.85),ie*6),this.zbase+=this.zvel*ie,this.moving&&(this.phase+=ie/this.p.T,this.phase>=1&&(this.phase--,this.cycles++,this.reselect=!0))}control(){if(this.symmetric&&this.turning&&this.clocking&&ii(We(this.actualYaw-this.ang))>.08&&this.tick-(this.rebase||0)>60){this.rebase=this.tick;let P=We(this.actualYaw-this.ang),B=un(P),U=Qe(P),G=W=>{let $=W[0]-this.X,q=W[1]-this.Y;W[0]=this.X+B*$-U*q,W[1]=this.Y+U*$+B*q};this.ang+=P;for(let W of this.active)G(this.dest[W]),this.air[W]&&(G(this.air[W].from),G(this.air[W].end))}this.path();let t=!1;for(let P of this.active){let B=this.air[P],U=this.p,G=du(this.phase-U.phase[P]);(B?this.t>=B.start+B.dur:this.moving&&G>=U.duty&&G<U.duty+ie/U.T)&&(t=!0)}(this.tick>=this.next||t)&&this.optimize(t);let{p:e,phase:n,X:r,Y:s,vx:a,vy:l,ang:u,ref:h,rate:d,active:f,acc:p,v:g,q:x}=this,[b]=this.bounce(e,n),y=this.mode==="bound"&&this.opts.hipHeight===Bn?4.55:5,_=this.symmetric&&!this.turning?y:1,w=We(pu(x)-u),E=ee(-1.9*_*w-.14*(g[5]-this.rotSpeed),-Mn(.49,_*.22),Mn(.49,_*.22)),S=-(g[0]-a)*Qe(this.course)+(g[1]-l)*un(this.course),A=ee(-.6*S,-1.1,1.1)*(this.mode==="bound"&&this.symmetric&&this.turning?.25:1);this.clip=0,this.guard=!1;for(let P=0;P<f.length;P++){let B=f[P],U=this.dest[B],G=du(n-e.phase[B]),W=B*4;if(!this.air[B]&&this.moving&&G>=e.duty&&G<e.duty+ie/e.T+1e-6){let X=e.T*(1-e.duty),j=this.legAnchor(B,X+.5*e.T*e.duty,this.plan.lead),et=Kr(j[0]-U[0],j[1]-U[1]),yt=Sn(1,5.8/Mn(.01,et));yt<1&&(j[0]=U[0]+yt*(j[0]-U[0]),j[1]=U[1]+yt*(j[1]-U[1]));let Ut=0;for(let Ot=1;Ot<7;Ot++){let it=Ot/7;Ut=Mn(Ut,this.floor((1-it)*U[0]+it*j[0],(1-it)*U[1]+it*j[1])+xe-((1-it)*U[2]+it*j[2]))}let pt={start:this.t,dur:X,from:U.slice(),end:j,peak:j.peak,lift:e.lift+Sn(.4,Ut*1.3)};this.survey?.treads&&(pt.lift=.33),this.survey?.cobbles&&(pt.lift=Mn(.19,pt.lift));let It=!j.unsafe&&!this.crossing&&this.clearance?.flight(this,B,pt);It&&(this.clearance.rejected=It),j.unsafe||It?(this.holdUntil=this.tick+160,this.rejected=(this.rejected||0)+1):this.air[B]=pt}let $=this.air[B];if($){let X=Sn(1,(this.t-$.start)/$.dur),j=fu(X);if($.peak!==void 0)Do($,X,U);else{for(let et=0;et<3;et++)U[et]=$.from[et]+($.end[et]-$.from[et])*j;U[2]+=$.lift*Qe(gu*X)**2}X>=1&&(this.air[B]=null)}else U[0]+=ie*(E*(U[1]-s)+A*Qe(this.course)),U[1]-=ie*(E*(U[0]-r)+A*un(this.course));let q=No(U[0]-r,U[1]-s,-u),Y=h.slice(W,W+4);(this.extra||this.hipHeight>He||this.opts.hipHeight>He?di:fi)(B,...q,U[2]-this.zbase-b,h,W);for(let X=0;X<4;X++){let j=W+X,et=Is[X][0]+.045,yt=Is[X][1]-.045;(h[j]<et||h[j]>yt)&&(this.guard=!0,this.guards++),h[j]=ee(h[j],et,yt);let Ut=(h[j]-Y[X])/ie;p[6+4*P+X]=ee((Ut-d[j])/ie,-130,130),d[j]=Ut}}p[0]=this.ax,p[1]=this.ay,f.length&&this.M.mj_mulM(this.m,this.d,this.buf2,p);let C=this.buf2.GetView(),L=this.d.ctrl,I=this.d.qfrc_bias,R=this.plan.forces;for(let P=0;P<f.length;P++){let B=f[P],U=4*B,G=3*B,W=h[U]+Ke[B]+u,$=h[U+1],q=$+h[U+2],Y=q+h[U+3],X=un(W),j=Qe(W),et=pn*un(Y),yt=et+Dn*un(q),Ut=yt+Fn*un($),pt=pn*Qe(Y),It=pt+Dn*Qe(q),Ot=It+Fn*Qe($),it=X*R[G]+j*R[G+1],ot=X*R[G+1]-j*R[G],ft=R[G+2],kt=[Ut*ot,Ut*ft-Ot*it,yt*ft-It*it,et*ft-pt*it];for(let Mt=0;Mt<4;Mt++){let dt=U+Mt,Dt=P*4+Mt,H=I[6+Dt]+(this.opts.ff??.93)*C[6+Dt]+30*d[dt]-(this.air[B]?0:this.opts.force??1)*kt[Mt]+a1[Mt]*(this.opts.kp??(this.plan.classic?.55:1))*(h[dt]-x[7+dt])+c1[Mt]*(this.opts.kd??(this.plan.classic?.72:1))*(d[dt]-g[6+dt]),ae=g[6+dt],Xt=ae<0?x[7+dt]-Is[Mt][0]:Is[Mt][1]-x[7+dt];if(Xt<.035+.009*ii(ae)&&ii(ae)>.25){let Zt=ee((.035+.009*ii(ae)-Xt)/.032,0,1);H=(1-Zt)*H-Zt*Math.sign(ae)*ti[Mt],this.guards++}this.u[dt]=L[Dt]=ee(H,-ti[Mt],ti[Mt]),ii(this.u[dt])>=ti[Mt]-1e-5&&this.clip++}}}step(){this.control(),this.physics(),this.tick++,this.clip&&this.totalClipped++;for(let t of this.active)for(let e=0;e<4;e++){let n=t*4+e,r=this.q[n+7],s=Sn(r-Is[e][0],Is[e][1]-r);this.jmin=Sn(this.jmin,s),s<0&&this.breach++;let a=this.u[n]*this.v[n+6]*ie;this.posWork+=Mn(0,a),this.negWork+=Mn(0,-a),this.u2+=ie*(this.u[n]/ti[e])**2}this.contacts?(this.prevContact&&this.offTicks>10&&!this.fault&&this.flights++,this.offTicks=0,this.prevContact=!0):(this.offTicks++,this.totalOff++)}};var{min:Hi,max:Ds,abs:h1,hypot:Dp,atan2:Fp,sin:Oo,cos:ko}=Math,_u=i=>h1(Fp(Oo(i),ko(i)));function u1(i,t){if(!t.assist)return 1/0;let e=cn(i).length,n=t.mode||"run";if(e<3)return 0;if(jr(n)||Ki(n))return Hi(Po(n),Ki(n)&&e<8?.35:1/0);if(n==="strider")return 1.5;if(e===3){let a=i|i<<8,l=a&a>>1;return l&a>>2?t.hipHeight>He?.7:.75:t.hipHeight>He?1:t.hipHeight===Bn?l?1.6:2.1:a&a>>3&(a>>1|a>>2)?1.9:2.1}let r=i===85||i===170;if(t.hipHeight>He)return e===4?r&&n==="trot"?1.55:r?1.15:.83:e===5?1.13:n==="stride"&&(e>=7||i===189)?1.95:e===6&&i===189?1.8:1.6;if(t.hipHeight===Bn){if(e===8||i===189)return{run:e===8?4:3.6,stride:e===8?3.2:3.6,trot:3.4,gallop:2.4,bound:2}[n]??2;if(e===4&&(i&15)===i>>4)return{stride:3.2,trot:2.8,run:2.2,gallop:2,bound:1.8}[n]??2;if(e===4&&n==="trot")return 2;if(e>=5&&n==="stride"){let a=~i&255,l=a|a<<8;return e===5?2.15:l&l>>1?2.45:2.65}return e===4?1.2:e===5?1.75:2.2}if(n==="stride"&&e===6&&i!==189)return 2.3;let s=(i&15)===i>>4;return e===4&&s?{stride:3.2,trot:2.8,run:2.4,gallop:2.4,bound:2}[n]??2.4:e===4?n==="run"?1.2:2.4:e===5?n==="run"?1.9:2:e===8||i===189||s?{stride:e===8?3.2:3.6,run:4.2,trot:3.4,gallop:e===8?3.2:2.8,bound:2.4}[n]??2.4:n==="bound"?1.5:2.8}function vu(i,t){return t.assist?{...t,speed:Hi(t.speed??2.4,u1(i,t))}:t}function f1(i,t){let e=1/0,n=i.active;for(let r=0;r<=8;r++){let s=i.t+r*.045;for(let a of n){let l=i.air[a],u=i.fit[a],h=a*4,d=u[0],f=u[1];if(l){let p=ee((s-l.start)/l.dur,0,1),g=p*p*p*(10+p*(-15+6*p));d=l.from[0]+g*(l.end[0]-l.from[0])+i.q[0]-i.X,f=l.from[1]+g*(l.end[1]-l.from[1])+i.q[1]-i.Y}t[h+2]=r?d-t[h]:0,t[h+3]=r?f-t[h+1]:0,t[h]=d,t[h+1]=f}for(let a=0;a<n.length;a++)for(let l=0;l<a;l++){let u=4*n[a],h=4*n[l],d=t[u]-t[h],f=t[u+1]-t[h+1],p=t[u+2]-t[h+2],g=t[u+3]-t[h+3],x=ee((d*p+f*g)/Ds(1e-10,p*p+g*g),0,1);d-=p*x,f-=g*x,e=Hi(e,d*d+f*f)}}return Math.sqrt(e)}function d1(i,t,e){let n=i.p,r=i.pose.body,s=i.course-i.ang,a=ko(s)*n.T*(n.duty*.5+.054),l=Oo(s)*n.T*(n.duty*.5+.054),u=Hi(i.opts.speed,i.cap);if(u<1.55||i.active.length<4)return 1/0;let h=.235+.075*Hi(1,_u(i.course-i.opts.course)/.15);for(let d=Hi(1.6,u);;d=Hi(u,d+.1)){for(let f of i.active)for(let p=0;p<2;p++){let g=p?1:-1,x=r[f][0]+g*a*d,b=r[f][1]+g*l*d;(i.hipHeight>He?di:fi)(f,x,b,xe-(i.hipHeight??He),e);let y=Ke[f],_=6*f+3*p,w=Fn*ko(e[1]);t[_]=Ui*ko(y)+w*ko(y+e[0]),t[_+1]=Ui*Oo(y)+w*Oo(y+e[0]),t[_+2]=Fn*Oo(e[1])}for(let f of i.active)for(let p of i.active)if(f<p)for(let g=0;g<2;g++){let x=6*f+3*g,b=6*p+3*(1-g),y=t[x]-t[b],_=t[x+1]-t[b+1],w=t[x+2]-t[b+2];if(y*y+_*_+w*w<h*h)return d-.1}if(d>=u)return 1/0}}var pc=class{constructor(){this.xy=new Float64Array(32),this.knees=new Float64Array(48),this.ik=new Float64Array(4),this.reach=1/0,this.pads=1/0,this.stress=0,this.observed=0,this.until=this.lossUntil=this.hold=0,this.reason="Ready",this.caution=1/0}redirect(t,e){if(t.active.length<4||Dp(t.vx,t.vy)<.35)return;let n=Ds(_u(e),_u(Fp(t.vy,t.vx)-t.opts.course));if(n<.17)return;let r=n>.65,s=r?.72:Ds(.85,2.8-3*n);this.corner=t.t<this.until?Hi(this.corner,s):s,this.until=Ds(this.until,t.t+(r?Ds(1.3,t.p.T):.65*t.p.T))}drop(t){this.lossUntil=t.t+Ds(.9,t.p.T),this.stress=0,this.hold=0}update(t){let e=t.active.length;if(this.observed+=(Dp(t.v[0],t.v[1])-this.observed)*ie/.18,this.stress+=((t.clip?1:0)-this.stress)*ie/.34,(t.tick%40===0||this.pattern!==t.p)&&(this.pattern=t.p,this.reach=d1(t,this.knees,this.ik)),t.tick%10===0&&(this.pads=f1(t,this.xy),e>=4&&!Ki(t.mode))){let s=t.tilt,a=t.jointMargin;if(s>.13||a<.035||this.pads<.38||this.stress>.48){let l=s>.21||a<.017||this.pads<.22;this.caution=Hi(this.hold>t.t?this.caution:1/0,l?.35:1.35),this.hold=t.t+.42,this.warning=this.pads<.38?"Foot gap":a<.035?"Joint":s>.13?"Tilt":"Torque"}}let n=Hi(t.target,t.cap,t.opts.speed);this.reason=n?n<t.opts.speed-.01?"Route":n<t.requested-.01?"Gait":"Cruise":"Brake";let r=(s,a)=>{s<n&&(n=s,this.reason=a)};return r(this.reach,"Knees"),t.loose&&e>=5&&r(2.35,"Support"),t.loose&&e>=4&&t.t<this.lossUntil+2.1&&t.clearance?.fallen?.length&&r(e===4?1.1:1.65,"Debris"),e===3&&!t.symmetric&&r(1.65,"Support"),e>=4&&t.pose.margin<.45&&r(.7,"Support"),t.t<this.until&&r(this.corner,"Turn"),t.t<this.lossUntil&&r(e>=5?1.45:e===4?.9:.28,"Catch"),t.t<this.hold&&r(this.caution,this.warning),n}};var{sin:mc,cos:gc,abs:_c,atan2:p1}=Math,yu=28,xu=i=>new Float64Array(i);function m1(i,t,e){for(let n=0;n<t;n++){let r=n;for(let a=n+1;a<t;a++)_c(i[a][n])>_c(i[r][n])&&(r=a);if(_c(i[r][n])<1e-9)return!1;if(n!==r){let a=i[r];i[r]=i[n],i[n]=a}let s=i[n];for(let a=n+1;a<t;a++){let l=i[a],u=l[n]/s[n];for(let h=n+1;h<=t;h++)l[h]-=u*s[h]}}for(let n=t-1;n>=0;n--){let r=i[n],s=r[t];for(let a=n+1;a<t;a++)s-=r[a]*e[a];if(e[n]=s/r[n],!Number.isFinite(e[n]))return!1}return!0}var vc=class{constructor(t){let{M:e,m:n}=t,r=n.nv;this.mass=new e.DoubleBuffer(r*r),this.jac=[0,1,2].map(()=>new e.DoubleBuffer(r*3)),this.dot=new e.DoubleBuffer(r*3),this.A=Array.from({length:yu},()=>xu(yu)),this.x=xu(yu),this.force=xu(24)}destroy(){for(let t of[this.mass,...this.jac,this.dot])t.delete()}step(t,e,n,r,s,a,l,u,h=null){let{M:d,m:f,d:p,active:g,fit:x}=t,{A:b,x:y}=this,_=f.nv,w=18,E=e.length,S=w+3*E;if(g.length!==3||E!==2&&E!==3&&!(E===1&&h?.walking&&l)||!l&&!h&&E===2)return!1;d.mj_fullM(f,p,this.mass);let A=this.mass.GetView(),C=p.qfrc_bias,L=p.qvel,I=p.qpos;for(let pt=0;pt<S;pt++)b[pt].fill(0);for(let pt=0;pt<6;pt++){for(let It=0;It<w;It++)b[pt][It]=A[_*pt+It];b[pt][S]=-C[pt]}for(let pt=0;pt<3;pt++){let It=g[pt],Ot=e.indexOf(It),it=Ot<0,ot=x[It].slice(),ft=6+4*pt,kt=w+3*Ot;if(it&&h&&It===h.front){for(let H=0;H<4;H++)b[ft+H][ft+H]=1,b[ft+H][S]=h.arm[H];continue}it||(ot[2]-=xe);let Mt=this.jac[it?2:Ot];d.mj_jac(f,p,Mt,null,ot,4+3*pt),d.mj_jacDot(f,p,this.dot,null,ot,4+3*pt);let dt=Mt.GetView(),Dt=this.dot.GetView();for(let H=0;H<3;H++){let ae=b[ft+H],Xt=_*H;if(!it)for(let fe=0;fe<6;fe++)b[fe][kt+H]=-dt[Xt+fe];let Zt=0,Ht=0;for(let fe=0;fe<w;fe++)ae[fe]=dt[Xt+fe],Zt-=Dt[Xt+fe]*L[fe],Ht+=ae[fe]*L[fe];ae[S]=Zt+(it?l[H+6]+50*(l[H+3]-Ht)+625*(l[H]-ot[H]):0)}b[ft+3][ft+1]=1,b[ft+3][S]=400*(u[It]-I[ft+2])-40*L[ft+1],h&&(b[ft+3][S]+=40*h.dpitch[It]+h.ddpitch[It]),h?.walking&&(b[ft+3][ft+2]=b[ft+3][ft+3]=1,b[ft+3][S]=144*(h.distal-I[ft+2]-I[ft+3]-I[ft+4])-24*(L[ft+1]+L[ft+2]+L[ft+3]))}let R=p.xmat,P=gc(s),B=mc(s),U=h?.axis??0,G=gc(U)*R[9]+mc(U)*R[10],W=gc(U)*R[12]+mc(U)*R[13],$=p1(P*W-B*G,P*G+B*W),q=h?.pitch??0,Y=-B*R[11]+P*R[14],X=-mc(q)*R[17]-gc(q)*(P*R[11]+B*R[14]),j=h?.walking,et=j?2:3;for(let pt=0;pt<et;pt++){let It=b[w+pt],Ot=h?pt===0?P*Y-B*X:pt===1?B*Y+P*X:-$:pt===0?R[14]:pt===1?-R[11]:-$,it=0;for(let ot=0;ot<3;ot++)It[3+ot]=R[9+3*pt+ot],it+=It[3+ot]*L[3+ot];It[S]=100*Ot+20*((pt===2?a:0)-it),h&&pt<2&&(It[S]+=(pt===0?B:-P)*(h.ddp+20*h.dp))}b[w+et][2]=1,b[w+et][S]=r[2]+144*(r[0]-I[2])+24*(r[1]-L[2]);let yt=w+et+1;for(let pt=0;pt<E-1;pt++){let It=b[yt++];for(let Ot=0;Ot<E;Ot++)It[w+3*Ot+2]=(pt===Ot?1:0)-n[pt]}if(j&&E===2){let pt=x[e[0]][0]-x[e[1]][0],It=x[e[0]][1]-x[e[1]][1],Ot=Math.hypot(pt,It),it=R[15]*L[3]+R[16]*L[4]+R[17]*L[5],ot=ee(-660*$-470*it,-260*Ot,260*Ot),ft=4*n[0]*n[1]*ot/(Ot*Ot),kt=b[yt++],Mt=b[yt++];kt[w]=Mt[w+1]=n[1],kt[w+3]=Mt[w+4]=-n[0],kt[S]=-ft*It,Mt[S]=ft*pt}else for(let pt=0;pt<E;pt++)for(let It=0;It<pt;It++){let Ot=b[yt++];for(let it=0;it<2;it++){let ot=x[e[pt]][it]-x[e[It]][it];Ot[w+3*pt+it]=n[It]*ot,Ot[w+3*It+it]=-n[pt]*ot}}if(!m1(b,S,y))return!1;this.force.fill(0);for(let pt=0;pt<E;pt++)for(let It=0;It<3;It++)this.force[3*e[pt]+It]=y[w+3*pt+It];let Ut=p.ctrl;t.clip=0;for(let pt=6;pt<w;pt++){let It=C[pt]+30*L[pt];for(let it=0;it<w;it++)It+=A[_*pt+it]*y[it];for(let it=0;it<E;it++){let ot=this.jac[it].GetView();for(let ft=0;ft<3;ft++)It-=ot[ft*_+pt]*y[w+3*it+ft]}let Ot=ti[(pt-6)%4];_c(It)>Ot&&t.clip++,t.u[4*g[pt-6>>2]+(pt-6)%4]=Ut[pt-6]=ee(It,-Ot,Ot)}return!0}};var{cos:ts,sin:Fs,abs:Ls,PI:g1,hypot:Lp,max:gr,min:yc,exp:Up,sqrt:Np}=Math,xc=(i,t,e)=>i+(t-i)*e;function _1(i,t){let e=1/i.dur,n=ee((t-i.start)*e,0,1),r=n*(1-n),s=1-2*n,a=[n*n*n*(10+n*(-15+6*n)),30*r*r*e,60*r*s*e*e],l=[64*r*r*r,192*r*r*s*e,384*r*(s*s-r)*e*e],u=[];for(let h=0;h<3;h++)for(let d=0;d<3;d++)u.push((h===0?i.from[d]:0)+(i.end[d]-i.from[d])*a[h]+(d===2?i.lift*l[h]:0));return u}var bc=class{constructor(t,e){this.dyn=new vc(t),this.axis=e;let n=Ke.indexOf(e);this.order=[(n+3)%8,n,(n+5)%8],this.h=t.hipHeight+t.extra,this.floor=t.q[2]-this.h,this.hv=0,this.fv=0,this.clock(this.h<2),this.start=null,this.index=0,this.pos=t.fit.map(r=>r.slice()),this.x=t.q[0],this.y=t.q[1],this.speed=0,this.rate=0,this.hold=[t.d.subtree_com[3],t.d.subtree_com[4]],this.pitches=new Float64Array(8)}clock(t){this.T=t?1.56:this.h<4?1.99:2.45,this.b=this.T/3,this.D=this.T*.28,this.lift=t?.11:this.h<4?.22:.42,this.amp=t?.012:this.h<4?.028:.052}destroy(){this.dyn.destroy()}anchor(t,e,n){let[r,s]=t.pose.body[e].map(h=>h*(this.steep?.82:1)),a=t.ang+this.rate*n,l=ts(a),u=Fs(a);return[this.x+n*t.vx+l*r-u*s,this.y+n*t.vy+u*r+l*s]}pair(t){let e=this.order[(t+1)%3],n=this.order[(t+2)%3];return[e,n,t%3===0?.61:t%3===2?.39:.5]}step(t){let e=t.hipHeight,n=Ls(e-this.h)<.035&&Ls(this.hv)<.04;if(this.start===null){let ht=e-this.h;this.hv+=ee(ee(4*ht,-1,1)-this.hv,-2*ie,2*ie),Ls(ht)<.002&&Ls(this.hv)<.015?(this.h=e,this.hv=0):this.h+=ie*this.hv,t.extra=this.h-t.hipHeight,this.clock(this.h<2.5)}let{b:r,D:s,order:a,pos:l,T:u,axis:h}=this,d=We((t.opts.auto?t.course-h:t.opts.yaw)-t.ang),f=n&&t.target>.01;f&&this.start===null&&(this.start=t.t+.9);let p=this.start===null?-99:t.t-this.start,g=this.h<2.5?.65:this.h<4?.82:t.opts.auto?1.08:.74;if(t.tick%50===0){let ht=t.ang+h,Ft=0;for(let de of[-2,0,2,3.5,4.5]){let ne=t.q[0]+de*ts(ht),z=t.q[1]+de*Fs(ht);Ft=gr(Ft,Lp(t.ground(ne+.5,z)-t.ground(ne-.5,z),t.ground(ne,z+.5)-t.ground(ne,z-.5)))}Ft>.29&&(this.slowUntil=t.t+4),this.steep=this.h>3&&t.t<this.slowUntil}let x=f?yc(t.target,g,this.steep?.52:this.rough?.65:1/0)*gr(0,1-Ls(d)*1.5):0;this.speed+=ee(x-this.speed,-.55*ie,.36*ie),this.rate+=ee((f?ee(d*.95,-.205,.205):0)-this.rate,-.23*ie,.23*ie),t.ang+=ie*this.rate,t.rotSpeed=this.rate;let b=t.opts.auto?t.ang+h:t.course;if(t.vx=this.speed*ts(b),t.vy=this.speed*Fs(b),this.x+=ie*t.vx,this.y+=ie*t.vy,t.X=t.q[0],t.Y=t.q[1],t.limitSpeed=x,t.turning=Ls(d)>.15,t.moving=this.start!==null,t.stage=t.turning?"Align":this.speed+.05<x?"Accelerate":f?"Cruise":"Brake",t.phase=this.start===null?0:(this.index*r+gr(0,p))/u%1,t.p.T=u,t.p.duty=1-s/u,t.p.lift=this.steep?.25:this.lift,a.forEach((ht,Ft)=>t.p.phase[ht]=(Ft/3+1-t.p.duty)%1),this.start!==null&&p<0&&(t.phase=1+p/u),t.governor.observed=this.speed,t.governor.reason=t.turning?"Align":this.rough?"Terrain":f?"Stride":"Brake",t.governor.pads=yc(...a.map((ht,Ft)=>Lp(l[ht][0]-l[a[(Ft+1)%3]][0],l[ht][1]-l[a[(Ft+1)%3]][1]))),this.start!==null&&!f&&this.speed<.04&&!t.air.some(Boolean)){t.M.mj_subtreeVel(t.m,t.d);let ht=t.d.subtree_com,Ft=t.d.subtree_linvel,de=t.d.subtree_angmom,ne=Np(9.81*gr(1,ht[5]-this.floor));this.hold=[ht[3]+(Ft[3]*(ht[5]-this.floor)+de[4]/t.mass)/ne,ht[4]+(Ft[4]*(ht[5]-this.floor)-de[3]/t.mass)/ne],this.x=t.q[0],this.y=t.q[1],this.speed=this.rate=0,this.start=null,this.index=0,this.did=!1,p=-99,this.center=[0,1].map(z=>a.reduce((N,Q)=>N+t.fit[Q][z],0)/3)}if(this.start===null&&this.center){for(let ht=0;ht<2;ht++)this.hold[ht]+=ee((this.center[ht]-this.hold[ht])*2,-.42,.42)*ie;[this.x,this.y]=this.hold}let y=a[this.index%3];if(p>=-1e-8&&!this.did&&a.some(ht=>ht!==y&&t.fz[ht]<40)&&(this.start+=ie,p-=ie),p>=-1e-8&&!this.did){let ht=this.anchor(t,y,(s+u)/2),[Ft,de,ne,z]=t.survey?.foot(...ht)??[...ht,t.ground(...ht)];ht[0]=Ft,ht[1]=de,ht[2]=ne+xe;let N=t.fit[y].slice();t.air[y]={from:N,end:ht,tripod:!0,lift:t.p.lift,start:this.start,dur:s};let Q=t.clearance?.flight(t,y,t.air[y]);Q||z===!1?(Q&&(t.clearance.rejected=Q),t.holdUntil=t.tick+240,t.rejected=(t.rejected||0)+1,t.air[y]=null,this.speed=0,this.start=t.t+.65,p=-.65,this.x=t.q[0],this.y=t.q[1],this.hold=[t.q[0],t.q[1]]):this.did=!0}p>=s&&t.air[y]&&(l[y]=t.dest[y]=t.air[y].end,t.air[y]=null);let _=t.air[y],w=_?_1(_,t.t):null;w&&(t.dest[y]=w.slice(0,3));let E=this.index,{d:S}=t;t.M.mj_subtreeVel(t.m,S);let A=S.subtree_com,C=S.subtree_linvel,L=S.subtree_angmom;for(let ht of a)!t.air[ht]&&t.fz[ht]>40&&(l[ht]=t.fit[ht].slice());let I=this.h-.32,R=Np(9.81/I),P=A[3]+(C[3]*(A[5]-this.floor)+L[4]/t.mass)/(I*R),B=A[4]+(C[4]*(A[5]-this.floor)-L[3]/t.mass)/(I*R),U=(ht,Ft)=>{let[de,ne,z]=this.pair(ht);return[xc(Ft[ne][0],Ft[de][0],z),xc(Ft[ne][1],Ft[de][1],z)]},G=l.slice(),W=-(r-s)*.5-p,$=Up(-R*gr(W,0)),q=this.hold[0]*(1-$),Y=this.hold[1]*(1-$);for(let ht=0;ht<10;ht++){let[Ft,de]=U(E+ht,G),ne=Up(-R*gr(0,W+r));q+=Ft*($-ne),Y+=de*($-ne),$=ne;let z=a[(E+ht)%3];G[z]=ht===0&&this.did?_?.end??l[z]:this.anchor(t,z,ht*r-p+.5*(s+u)),W+=r}let X=U(E,G);q+=$*X[0],Y+=$*X[1];let j=4.8,[et,yt,Ut]=this.pair(E),[pt,It]=U(E,l),Ot=j*(P-q),it=j*(B-Y),ot,ft;if(_){let ht=l[et][0]-l[yt][0],Ft=l[et][1]-l[yt][1],de=ee(Ut+(Ot*ht+it*Ft)/(ht*ht+Ft*Ft),.1,.9);ot=[et,yt],ft=[de,1-de]}else{let[ht,Ft]=p<0?this.hold:U(E+1,l),de=ee(p<0?-p/.45:(p-s)/(r-s),0,1);pt=xc(pt,ht,de)+Ot,It=xc(It,Ft,de)+it;let[ne,z,N]=a.map(Et=>l[Et]),Q=ne[0]-N[0],mt=ne[1]-N[1],bt=z[0]-N[0],at=z[1]-N[1],Gt=Q*at-mt*bt,Rt=((pt-N[0])*at-(It-N[1])*bt)/Gt,Kt=(Q*(It-N[1])-mt*(pt-N[0]))/Gt;ot=a,ft=[Rt,Kt,1-Rt-Kt].map(Et=>ee(Et,.02,.9));let Qt=ft.reduce((Et,Bt)=>Et+Bt);ft=ft.map(Et=>Et/Qt)}let kt=2*g1/r,Mt=this.steep?.028:this.amp,dt=kt*(p-s*.5),Dt=p<-(r-s)*.5?[this.h-Mt,0,0]:[this.h+Mt*ts(dt),-Mt*kt*Fs(dt),-Mt*kt*kt*ts(dt)],H=a.map(ht=>(t.air[ht]?.end??l[ht])[2]-xe),ae=yc(...H),Xt=gr(...H);this.rough=Xt-ae>.3;let Zt=H.reduce((ht,Ft)=>ht+Ft,0)/3,Ht=t.survey?.treads?Zt:yc(ae+.035,Zt);this.fv+=ee(ee(3*(Ht-this.floor),-.5,.5)-this.fv,-ie,ie),this.floor+=ie*this.fv,Dt[0]+=this.floor,Dt[1]+=this.hv+this.fv,t.zbase=Dt[0];let fe=this.pitches;for(let ht of a){let Ft=ht===y&&w?w:l[ht],de=Ft[0]-t.q[0],ne=Ft[1]-t.q[1],z=[];di(ht,de*ts(t.ang)+ne*Fs(t.ang),ne*ts(t.ang)-de*Fs(t.ang),Ft[2]-Dt[0],z),fe[ht]=z[1]}if(this.dyn.step(t,ot,ft,Dt,t.ang,this.rate,w,fe)||(t.fault="Tripod dynamics"),!t.plan||t.tick%12===0){let ht=t.plan??={h:.12,gate:new Uint8Array(12),forces:new Float64Array(288)};ht.forces.fill(0);for(let Ft=0;Ft<12;Ft++){let de=p+ht.h*Ft,ne=Math.floor(de/r),z=de-ne*r,N=de>=0&&z<s?a[(E+ne)%3]:-1;ht.gate[Ft]=N<0?t.mask:t.mask&~(1<<N);for(let Q of a){let[mt,,bt]=this.pair(E+gr(0,ne)),at=N<0?1/3:Q===N?0:Q===mt?bt:1-bt;ht.forces[24*Ft+3*Q+2]=Ft?at*t.mass*9.81:this.dyn.force[Q*3+2]}}}p+ie>=r-1e-8&&(this.start+=r,this.index++,this.index%3===0&&t.cycles++,this.did=!1)}};var Sc=class extends fc{control(){if(super.control(),!(!this.loose||this.active.length!==4||this.opts.brakeGuard===!1)){this.clip=0;for(let t=0;t<this.active.length;t++)for(let e=0;e<4;e++){let n=4*this.active[t]+e,r=this.q[7+n],s=this.v[6+n],a=s<0?r-To[e][0]:To[e][1]-r,l=1.5*(s*s*.5/[34,30,32,33][e]+Math.abs(s)*.004)+.025;if(a<l&&Math.abs(s)>.08){let u=ee((l-a)/.055,0,1);this.u[n]=this.d.ctrl[4*t+e]=(1-u)*this.u[n]-u*Math.sign(s)*ti[e],this.guards++}Math.abs(this.u[n])>=ti[e]-1e-5&&this.clip++}}}legAnchor(t,e,n=0){let r=super.legAnchor(t,e,n),s=this.p;if(r.unsafe||!this.loose||!this.opts.assist||!this.opts.recover||this.mode!=="run"||this.active.length<5||!this.clearance?.loose?.length||this.crossing)return r;let a=s.T*(1-s.duty);if(Math.abs(e-(a+.5*s.T*s.duty))>1e-6)return r;let l=h=>this.clearance.flight(this,t,{start:this.t,dur:a,from:this.dest[t].slice(),end:h,lift:s.lift}),u=l(r);if(!u||u.box.id>=0)return r;for(let h of[-.24,.24,-.44,.44,-.62,.62]){let d=super.legAnchor(t,e,n+h);if(!d.unsafe&&!l(d))return d}return r}command(t={}){let e=this.p;this.capture=null;let n=this.loose&&this.tick>this.afterDrop&&this.moving&&this.mode==="run"&&this.active.length>=5;super.command(t),n&&this.mode==="run"&&this.opts.recover&&this.opts.assist&&this.opts.catchStep!==!1?this.transfer(e):this.exchange?.start!==this.tick&&(this.exchange=null)}transfer(t){this.phase=(1+this.phase+this.p.duty-t.duty)%1,this.p={...this.p,phase:t.phase};let e=this.active.filter(r=>t.phase[r]===0).length;if(Math.min(e,this.active.length-e)<2)return;let n=[this.p];for(let r of this.choices)n.some(s=>s.duty===r.duty&&s.T===r.T)||n.push({...r,phase:t.phase});this.choices=n}release(t){let e=this.mask,n=this.exchange?.start===this.tick?this.exchange.prior:this.p;if(super.release(t),e===this.mask||!this.opts.recover||this.opts.catchStep===!1||(this.exchange=null,this.opts.assist&&this.moving&&this.active.length>=5&&n.phase.every(s=>s===0||s===.5)&&(this.exchange={start:this.tick,prior:n}),this.active.length!==4||this.mode!=="trot")||this.mask>>4===(this.mask&15))return;let r=s=>this.active.reduce((a,l)=>{let u=this.air[l],h=u&&u.start+u.dur-this.t>.16,d=this.dest[l],f=d[0]-this.X,p=d[1]-this.Y,g=this.pose.body[l],x=Math.cos(this.ang),b=Math.sin(this.ang),y=(x*g[0]-b*g[1]-f)*this.vx+(b*g[0]+x*g[1]-p)*this.vy+(h?2:0);return a+(s.phase[l]===0?y:0)},0);this.capture={start:this.tick,heading:this.heading,choices:this.choices},this.choices=[...this.choices].sort((s,a)=>r(a)-r(s)).slice(0,1),this.p=this.choices[0],this.phase=.28,this.heading=this.ang;for(let s of this.active){let a=this.air[s],l=this.dest[s];if(!a||a.start+a.dur-this.t<.09)continue;let u=this.floor(l[0],l[1])+xe,h=Math.max(.14,Math.sqrt(Math.max(0,l[2]-u))*.33),d=l[0]+.18*this.vx,f=l[1]+.18*this.vy,p=[d,f,this.floor(d,f)+xe];if(this.survey){let x=this.q[0]-this.X,b=this.q[1]-this.Y,[y,_,w,E]=this.survey.foot(d+x,f+b);if(E===!1)continue;p=[y-x,_-b,w+xe]}let g={start:this.t,dur:h,lift:0,from:l.slice(),end:p};this.clearance?.flight(this,s,g)||(this.air[s]=g)}}path(){let t=this.exchange;t&&this.tick===t.start&&(this.mode==="run"||this.mode==="stride"?this.transfer(t.prior):this.exchange=null);let e=this.capture;if(e){let n=(this.tick-e.start)*ie;n>.7&&(this.choices=e.choices),n>=1.5&&(this.heading=e.heading,this.capture=null)}super.path(),this.exchange&&((this.tick-t.start)*ie<this.p.T?this.reselect=!1:this.exchange=null)}};var{sin:Op,cos:kp,abs:Bo,min:_i,hypot:Mc,PI:Bp}=Math;function Us(i){return cn(i).length!==3?null:Ke.find((t,e)=>i>>e&1&&i>>(e+3)%8&1&&i>>(e+5)%8&1)??null}function zp(i,t){if(!t.assist||t.auto===!1||!["bound","strider"].includes(t.mode))return null;let e=Us(i);return e===null?null:We((t.course??0)-e)}function v1(i,t){return t.assist&&t.speed>2.4&&cn(i).length===4&&Qr(i,t).minJoint<.12}var Vp=class extends Sc{constructor(t,e={}){let n=e.mask??255,r=e.speed??2.4;e.hipHeight==null&&e.mode==="strider"&&(e={...e,hipHeight:Ms}),e=vu(n,e);let s=zp(n,e),a=v1(n,e);super(t,s!==null?{...e,yaw:s,auto:!1}:a?{...e,speed:2.4}:e),s!==null&&(this.opts.auto=!0,this.opts.yaw=e.yaw??0),this.requested=r,this.governor=new pc,this.stage="Ready",this.limitSpeed=_i(this.cap,this.target),this.aimYaw=this.heading,this.ramp=this.limitSpeed,this.changeTick=-1e4,this.aligned=this.driftTime=0,this.tripod(s)}tripod(t){let e=this.active.length===3&&this.mode==="bound"&&(this.hipHeight===Ms||this.opts.assist&&this.opts.auto!==!1);if(this.symmetric=e||t!==null||!!(this.opts.assist&&this.opts.auto===!1&&(this.mode==="strider"||this.mode==="bound")&&Us(this.mask)!==null),this.clocking=!1,this.narrowPivot=this.symmetric&&this.mode==="bound"&&this.pose.margin<.45,this.mode==="strider"){this.primary=this.p,this.cap=_i(this.cap,1.5);return}if(this.primary=null,!this.symmetric)return;let n=this.opts.hipHeight===Bn;this.p={...this.p,T:.48,duty:n?.49:.56,mid:n?.245:.28,freq:1,amp:.08,lift:n?.12:.14,name:"Axial bound",phase:Array(8).fill(0)},this.choices=[this.p],this.primary=this.p}command(t={}){if((t.mode!==void 0||t.speed===0)&&(this.pendingSlew=null),t.speed===0&&t.mode===void 0&&(this.capture||this.exchange||this.boundUntil!=null||this.braced)){this.requested=this.target=this.opts.speed=0;return}let e=this.aimYaw,n=this.mode,r=this.opts.course;(t.mode!==void 0||t.course!==void 0||t.speed!==void 0)&&(this.braced=!1,this.boundUntil=null),this.requested=t.speed??this.requested;let s=vu(this.mask,{...this.opts,...t,speed:this.requested});super.command({...t,speed:s.speed});let a=zp(this.mask,this.opts);if(this.opts.assist&&this.active.length===4&&this.pose.minJoint<.12&&this.target>2.4?(this.target=this.opts.speed=2.4,this.pose=Qr(this.mask,{...this.opts,speed:2.4,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()):a!==null&&(this.pose=Qr(this.mask,{...this.opts,auto:!1,yaw:a}),this.setup()),this.tripod(a),this.aimYaw=this.heading,!this.opts.assist)return;if(t.course!==void 0&&this.governor.redirect(this,this.opts.course-r),this.mode==="strider"&&this.symmetric&&t.speed===0){this.turning=!1;return}(this.tick>0&&n==="bound"&&this.mode==="strider"&&this.symmetric||Bo(We(e-this.heading))>.1||Bo(We(this.actualYaw-this.heading))>.14)&&this.startTurn()}slew(t){if(this.braced)return;if(!this.opts.assist||this.active.length<3)return this.command(t);if(this.capture||this.boundUntil!=null||this.exchange){this.pendingSlew={...this.pendingSlew,...t};return}let{p:e,phase:n,clocking:r,primary:s,symmetric:a,turning:l,changeTick:u}=this,h=t.course!==void 0||t.yaw!==void 0;if(this.command(t),t.hipHeight!=null&&(this.mode==="run"||this.mode==="gallop")&&this.active.length>=6)this.p={...e,lift:this.p.lift,amp:this.p.amp};else if(t.hipHeight!=null&&a&&!r&&this.mode==="bound"){this.reselect=!1;return}else this.p=e;this.phase=n,this.reselect=!1,this.active.length>3?(this.slewUntil=this.tick+Math.round(Math.max(1.3,e.T)/ie),h&&(this.steerUntil=this.slewUntil)):(a||!this.opts.auto&&Us(this.mask)!==null)&&(this.symmetric=!0,this.primary=t.hipHeight!=null?this.primary:s??e,this.clocking=r,this.choices=[e],l&&this.turning&&(this.changeTick=u))}startTurn(){this.changeTick=this.tick,this.aligned=this.driftTime=0,this.turning=!0}release(t){let e=this.mask,n=this.active.length;(e&t)!==e&&(this.pendingSlew=this.steerUntil=this.slewUntil=null);let r=this.active.find(l=>!(t>>l&1)),s=!!this.air[r],a=n===6&&this.mode==="stride"&&this.pose.travel[r]?.[0]>1.6&&Mc(this.vx,this.vy)>2.4;super.release(t),!(e===this.mask||!this.opts.assist)&&(this.active.length>=5&&this.opts.recover&&["stride","gallop"].includes(this.mode)&&this.command({mode:"run"}),this.governor.drop(this),this.startTurn(),this.opts.recover&&(a&&this.active.length===5&&(this.command({mode:"bound"}),this.phase=s?.15:.175,this.boundUntil=this.tick+Math.round((2-this.phase)*this.p.T/ie)),n===4&&this.active.length===3&&Us(this.mask)===null&&this.brace()))}brace(){this.braced=!0,this.pose=Qr(this.mask,{...this.opts,auto:!1,yaw:this.ang,speed:1.65}),this.setup(),this.aimYaw=this.heading;let t=kp(this.ang),e=Op(this.ang);for(let n of this.active){let r=this.air[n];if(!r||r.peak!==void 0)continue;let s=r.start+r.dur-this.t;if(s<.18)continue;let a=this.pose.body[n],l=r.end,u=(l[0]+this.X+t*a[0]-e*a[1]+this.vx*(s+.18))*.5,h=(l[1]+this.Y+e*a[0]+t*a[1]+this.vy*(s+.18))*.5;if(Mc(u-l[0],h-l[1])>3*s)continue;let d=this.q[0]-this.X,f=this.q[1]-this.Y,[p,g,x,b]=this.survey?.foot(u+d,h+f)??[u+d,h+f,this.floor(u,h)];if(b===!1)continue;let y=[p-d,g-f,x+xe],_=(this.t-r.start)/r.dur,w=_*_*_*(10+_*(-15+6*_)),E=r.from.map((A,C)=>A-(y[C]-l[C])*w/(1-w)),S={...r,from:E,end:y};this.clearance?.flight(this,n,S)||(this.air[n]=S)}}bounce(t,e){if(!this.symmetric||t!==this.primary||!this.moving)return super.bounce(t,e);let n=2*Bp*(e-t.mid);return[-t.amp*kp(n),t.amp*2*Bp/t.T*Op(n)]}switchClock(t){this.choices=[this.p=t],this.phase=0,this.next=0}pivot(){let t=Array(8).fill(0);if(this.narrowPivot){let s=this.active.find(u=>this.mask>>(u+7)%8&1&&this.mask>>(u+1)%8&1),a=this.active.indexOf(s),l=We(this.aimYaw-this.actualYaw)>0?1:2;this.active.forEach((u,h)=>t[u]=(h+3-a)*l%3/3),this.switchClock({...this.primary,T:.46,duty:.74,amp:0,lift:.04,phase:t,name:"Pivot steps"}),this.clocking=!0;return}let e=this.active.indexOf(Ke.indexOf(Us(this.mask))),n=this.opts.auto&&this.mode==="bound"&&this.opts.hipHeight===Bn,r=We(this.aimYaw-this.actualYaw)>0!==n?1:2;this.active.forEach((s,a)=>t[s]=(a+3-e)*r%3/3),this.switchClock({...this.primary,T:.48,duty:n?.5:.67,amp:0,lift:n?.07:.075,phase:t,name:"Pivot steps"}),this.clocking=!0}optimize(t){super.optimize(this.mode==="strider"?!1:t)}destroy(){this.stride?.destroy(),this.stride=null,super.destroy()}control(){if(this.mode==="strider"&&this.symmetric)return this.stride??=new bc(this,Us(this.mask)),this.stride.step(this);this.stride&&(this.stride.destroy(),this.stride=null,this.lowerStride=!1,this.X=this.q[0],this.Y=this.q[1],this.zbase=this.q[2],this.zvel=0,this.ref.set(this.q.subarray(7)),this.rate.fill(0),this.dest=this.fit.map(r=>r.slice()),this.air.fill(null),this.extra=0,this.plan=null,this.phase=0,this.moving=!1);let t=this.target,e=this.course;if(this.boundUntil!=null&&this.tick>=this.boundUntil){let r=this.pendingSlew;this.exchange=null,this.command({mode:"run"}),this.phase=0,this.pendingSlew=r,this.course=e,this.target=t}if(this.pendingSlew&&!this.capture&&this.boundUntil==null&&!this.exchange){let r=this.pendingSlew;this.pendingSlew=null,this.slew(r),this.target=t,this.course=e}this.pendingSlew?.speed!=null&&(this.target=_i(this.target,this.pendingSlew.speed)),this.braced&&(this.target=0),this.tick<this.steerUntil&&(this.target=_i(this.target,.72)),!this.opts.auto&&(this.active.length===4||this.active.length===6)&&(this.target=_i(this.target,2.4));let n=this.symmetric&&!this.opts.auto;n&&(this.target=_i(this.target,.85)),n&&!this.clocking&&Mc(this.vx,this.vy)<.65&&(this.target>.01||Bo(We(this.aimYaw-this.ang))>.005)&&this.pivot(),this.symmetric&&this.turning&&(this.target=this.narrowPivot?0:_i(this.target,.28)),this.narrowPivot&&this.hipHeight===Ms&&this.p!==this.primary&&(this.target=_i(this.target,.25)),super.control(),this.target=t,this.course=e}path(){if(!this.opts.assist||this.active.length<3){this.stage=this.active.length<3?"Brake":"Trial",this.limitSpeed=_i(this.cap,this.target),super.path();return}let t=this.aimYaw,e=this.active.length,n=Bo(We(t-this.actualYaw)),r=Mc(this.vx,this.vy),s=this.cap;this.symmetric&&!this.turning&&(this.mode!=="strider"||this.target>.01)&&(this.driftTime=n>.15?this.driftTime+ie:0,this.driftTime>.32&&this.startTurn());let a=(this.tick-this.changeTick)*ie,l=this.capture?1.5:e===3?.4:.18,u=this.governor,h=u.update(this),d=this.symmetric?.036:.1;if(this.turning){let f=n<d&&this.tilt<.13&&this.jointMargin>.025&&!this.capture&&a>l;this.aligned=f?this.aligned+ie:0,this.symmetric&&r<.6&&!this.clocking&&a>l&&n>d&&this.pivot();let p=this.narrowPivot||this.mode==="strider"&&!this.opts.compact;this.aligned>.18&&(!this.clocking||!p||this.contacts===this.mask&&this.air.every(g=>!g||g.start+g.dur-this.t<.026))&&(this.clocking&&this.opts.auto&&((!this.narrowPivot||this.hipHeight!==Ms)&&this.switchClock(this.primary),this.clocking=!1),this.turning=!1)}if(this.turning?(this.ramp=_i(h,e===3?.28:e===4?.9:1.45),this.stage=a<l?"Catch":"Align"):(this.ramp=_i(h,this.ramp+ie*1.6),this.stage=h<.01?"Brake":this.ramp+.05<h||r+.15<h?"Accelerate":"Cruise"),this.braced?(u.reason="Brace",this.stage="Brace"):this.turning&&this.ramp<=h&&h>0?u.reason=this.stage:this.ramp+.05<h&&(u.reason="Ramp"),this.tick<this.steerUntil&&this.ramp===.72&&(u.reason="Turn"),this.limitSpeed=this.ramp,this.symmetric||(this.target=this.ramp),this.cap=this.ramp,this.turning&&!this.capture){let f=this.narrowPivot?.13:this.symmetric?.2:e===4?ee(this.pose.minJoint+.078,.14,.36):.23;this.heading=this.ang+ee(We(this.aimYaw-this.ang),-f/1.6,f/1.6),!this.symmetric&&r>1.55&&(this.heading=this.ang),this.symmetric&&(r>.65||Bo(We(this.ang-this.actualYaw))>.23&&n>d)&&(this.heading=this.ang)}super.path(),this.tick<this.slewUntil&&(this.reselect=!1),!this.capture&&this.turning&&(this.heading=this.aimYaw),this.cap=s}};var y1=(async function(i={}){var t,e=i,n=typeof window=="object",r=typeof WorkerGlobalScope<"u",s=typeof process=="object"&&process.versions?.node&&process.type!="renderer",a=!n&&!s&&!r;if(s){let{createRequire:o}=await import("module");var l=o(import.meta.url)}var u=[],h="./this.program",d=(o,c)=>{throw c},f=import.meta.url,p="";function g(o){return e.locateFile?e.locateFile(o,p):p+o}var x,b;if(s){if(!(typeof process=="object"&&process.versions?.node&&process.type!="renderer"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");var y=process.versions.node,_=y.split(".").slice(0,3);if(_=_[0]*1e4+_[1]*100+_[2].split("-")[0]*1,_<16e4)throw new Error("This emscripten-generated code requires node v16.0.0 (detected v"+y+")");var w=l("fs");f.startsWith("file:")&&(p=l("path").dirname(l("url").fileURLToPath(f))+"/"),b=c=>{c=R(c)?new URL(c):c;var m=w.readFileSync(c);return I(Buffer.isBuffer(m)),m},x=async(c,m=!0)=>{c=R(c)?new URL(c):c;var v=w.readFileSync(c,m?void 0:"utf8");return I(m?Buffer.isBuffer(v):typeof v=="string"),v},process.argv.length>1&&(h=process.argv[1].replace(/\\/g,"/")),u=process.argv.slice(2),d=(c,m)=>{throw process.exitCode=c,m}}else if(a){if(typeof process=="object"&&process.versions?.node&&process.type!="renderer"||typeof window=="object"||typeof WorkerGlobalScope<"u")throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)")}else if(n||r){try{p=new URL(".",f).href}catch{}if(!(typeof window=="object"||typeof WorkerGlobalScope<"u"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");r&&(b=o=>{var c=new XMLHttpRequest;return c.open("GET",o,!1),c.responseType="arraybuffer",c.send(null),new Uint8Array(c.response)}),x=async o=>{if(R(o))return new Promise((m,v)=>{var M=new XMLHttpRequest;M.open("GET",o,!0),M.responseType="arraybuffer",M.onload=()=>{if(M.status==200||M.status==0&&M.response){m(M.response);return}v(M.status)},M.onerror=v,M.send(null)});var c=await fetch(o,{credentials:"same-origin"});if(c.ok)return c.arrayBuffer();throw new Error(c.status+" : "+c.url)}}else throw new Error("environment detection error");var E=console.log.bind(console),S=console.error.bind(console);I(!a,"shell environment detected but not enabled at build time.  Add `shell` to `-sENVIRONMENT` to enable.");var A;typeof WebAssembly!="object"&&S("no native wasm support detected");var C=!1,L;function I(o,c){o||at("Assertion failed"+(c?": "+c:""))}var R=o=>o.startsWith("file://");function P(){var o=Zh();I((o&3)==0),o==0&&(o+=4),Dt[o>>2]=34821223,Dt[o+4>>2]=2310721022,Dt[0]=1668509029}function B(){if(!C){var o=Zh();o==0&&(o+=4);var c=Dt[o>>2],m=Dt[o+4>>2];(c!=34821223||m!=2310721022)&&at(`Stack overflow! Stack cookie has been overwritten at ${$t(o)}, expected hex dwords 0x89BACDFE and 0x2135467, but received ${$t(m)} ${$t(c)}`),Dt[0]!=1668509029&&at("Runtime error: The application has corrupted its heap memory area (address zero)!")}}class U extends Error{}class G extends U{}class W extends U{constructor(c){super(c),this.excPtr=c;let m=Od(c);this.name=m[0],this.message=m[1]}}var $=!0;(()=>{var o=new Int16Array(1),c=new Int8Array(o.buffer);if(o[0]=25459,c[0]!==115||c[1]!==99)throw"Runtime error: expected the system to be little-endian! (Run with -sSUPPORT_BIG_ENDIAN to bypass)"})();function q(o){Object.getOwnPropertyDescriptor(e,o)||Object.defineProperty(e,o,{configurable:!0,set(){at(`Attempt to set \`Module.${o}\` after it has already been processed.  This can happen, for example, when code is injected via '--post-js' rather than '--pre-js'`)}})}function Y(o){return()=>I(!1,`call to '${o}' via reference taken before Wasm module initialization`)}function X(o){Object.getOwnPropertyDescriptor(e,o)&&at(`\`Module.${o}\` was supplied but \`${o}\` not included in INCOMING_MODULE_JS_API`)}function j(o){return o==="FS_createPath"||o==="FS_createDataFile"||o==="FS_createPreloadedFile"||o==="FS_unlink"||o==="addRunDependency"||o==="FS_createLazyFile"||o==="FS_createDevice"||o==="removeRunDependency"}function et(o,c){typeof globalThis<"u"&&!Object.getOwnPropertyDescriptor(globalThis,o)&&Object.defineProperty(globalThis,o,{configurable:!0,get(){c()}})}function yt(o,c){et(o,()=>{ye(`\`${o}\` is not longer defined by emscripten. ${c}`)})}yt("buffer","Please use HEAP8.buffer or wasmMemory.buffer"),yt("asm","Please use wasmExports instead");function Ut(o){et(o,()=>{var c=`\`${o}\` is a library symbol and not included by default; add it to your library.js __deps or to DEFAULT_LIBRARY_FUNCS_TO_INCLUDE on the command line`,m=o;m.startsWith("_")||(m="$"+o),c+=` (e.g. -sDEFAULT_LIBRARY_FUNCS_TO_INCLUDE='${m}')`,j(o)&&(c+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),ye(c)}),pt(o)}function pt(o){Object.getOwnPropertyDescriptor(e,o)||Object.defineProperty(e,o,{configurable:!0,get(){var c=`'${o}' was not exported. add it to EXPORTED_RUNTIME_METHODS (see the Emscripten FAQ)`;j(o)&&(c+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),at(c)}})}var It,Ot,it,ot,ft,kt,Mt,dt,Dt,H,ae,Xt,Zt,Ht=!1;function fe(){var o=it.buffer;ot=new Int8Array(o),kt=new Int16Array(o),ft=new Uint8Array(o),Mt=new Uint16Array(o),dt=new Int32Array(o),Dt=new Uint32Array(o),H=new Float32Array(o),ae=new Float64Array(o),Xt=new BigInt64Array(o),Zt=new BigUint64Array(o)}I(typeof Int32Array<"u"&&typeof Float64Array<"u"&&Int32Array.prototype.subarray!=null&&Int32Array.prototype.set!=null,"JS engine does not provide full typed array support");function ht(){if(e.preRun)for(typeof e.preRun=="function"&&(e.preRun=[e.preRun]);e.preRun.length;)At(e.preRun.shift());q("preRun"),Z(Yt)}function Ft(){I(!Ht),Ht=!0,B(),!e.noFSInit&&!D.initialized&&D.init(),pe.init(),qr.__wasm_call_ctors(),D.ignorePermissions=!1}function de(){if(B(),e.postRun)for(typeof e.postRun=="function"&&(e.postRun=[e.postRun]);e.postRun.length;)Lt(e.postRun.shift());q("postRun"),Z(Pt)}var ne=0,z=null,N={},Q=null;function mt(o){ne++,e.monitorRunDependencies?.(ne),o?(I(!N[o]),N[o]=1,Q===null&&typeof setInterval<"u"&&(Q=setInterval(()=>{if(C){clearInterval(Q),Q=null;return}var c=!1;for(var m in N)c||(c=!0,S("still waiting on run dependencies:")),S(`dependency: ${m}`);c&&S("(end of list)")},1e4))):S("warning: run dependency added without ID")}function bt(o){if(ne--,e.monitorRunDependencies?.(ne),o?(I(N[o]),delete N[o]):S("warning: run dependency removed without ID"),ne==0&&(Q!==null&&(clearInterval(Q),Q=null),z)){var c=z;z=null,c()}}function at(o){e.onAbort?.(o),o="Aborted("+o+")",S(o),C=!0;var c=new WebAssembly.RuntimeError(o);throw Ot?.(c),c}function Gt(o,c){return(...m)=>{I(Ht,`native function \`${o}\` called before runtime initialization`);var v=qr[o];return I(v,`exported native function \`${o}\` not found`),I(m.length<=c,`native function \`${o}\` called with ${m.length} args but expects ${c}`),v(...m)}}var Rt;function Kt(){return e.locateFile?g("mujoco.wasm"):new URL("mujoco.wasm",import.meta.url).href}function Qt(o){if(o==Rt&&A)return new Uint8Array(A);if(b)return b(o);throw"both async and sync fetching of the wasm failed"}async function Et(o){if(!A)try{var c=await x(o);return new Uint8Array(c)}catch{}return Qt(o)}async function Bt(o,c){try{var m=await Et(o),v=await WebAssembly.instantiate(m,c);return v}catch(M){S(`failed to asynchronously prepare wasm: ${M}`),R(Rt)&&S(`warning: Loading from a file URI (${Rt}) is not supported in most browsers. See https://emscripten.org/docs/getting_started/FAQ.html#how-do-i-run-a-local-webserver-for-testing-why-does-my-program-stall-in-downloading-or-preparing`),at(M)}}async function ue(o,c,m){if(!o&&typeof WebAssembly.instantiateStreaming=="function"&&!R(c)&&!s)try{var v=fetch(c,{credentials:"same-origin"}),M=await WebAssembly.instantiateStreaming(v,m);return M}catch(T){S(`wasm streaming compile failed: ${T}`),S("falling back to ArrayBuffer instantiation")}return Bt(c,m)}function te(){return{env:jd,wasi_snapshot_preview1:jd}}async function zt(){function o(F,O){return qr=F.exports,it=qr.memory,I(it,"memory not found in wasm exports"),fe(),ja=qr.__indirect_function_table,I(ja,"table not found in wasm exports"),Uv(qr),bt("wasm-instantiate"),qr}mt("wasm-instantiate");var c=e;function m(F){return I(e===c,"the Module object should not be replaced during async compilation - perhaps the order of HTML elements is wrong?"),c=null,o(F.instance)}var v=te();if(e.instantiateWasm)return new Promise((F,O)=>{try{e.instantiateWasm(v,(V,J)=>{F(o(V,J))})}catch(V){S(`Module.instantiateWasm callback failed with error: ${V}`),O(V)}});Rt??=Kt();var M=await ue(A,Rt,v),T=m(M);return T}class ge{name="ExitStatus";constructor(c){this.message=`Program terminated with exit(${c})`,this.status=c}}var Z=o=>{for(;o.length>0;)o.shift()(e)},Pt=[],Lt=o=>Pt.push(o),Yt=[],At=o=>Yt.push(o),xt=!0,$t=o=>(I(typeof o=="number"),o>>>=0,"0x"+o.toString(16).padStart(8,"0")),ct=o=>Gd(o),gt=()=>Xd(),ye=o=>{ye.shown||={},ye.shown[o]||(ye.shown[o]=1,s&&(o="warning: "+o),S(o))},Zn=typeof TextDecoder<"u"?new TextDecoder:void 0,rn=(o,c=0,m=NaN)=>{for(var v=c+m,M=c;o[M]&&!(M>=v);)++M;if(M-c>16&&o.buffer&&Zn)return Zn.decode(o.subarray(c,M));for(var T="";c<M;){var F=o[c++];if(!(F&128)){T+=String.fromCharCode(F);continue}var O=o[c++]&63;if((F&224)==192){T+=String.fromCharCode((F&31)<<6|O);continue}var V=o[c++]&63;if((F&240)==224?F=(F&15)<<12|O<<6|V:((F&248)!=240&&ye("Invalid UTF-8 leading byte "+$t(F)+" encountered when deserializing a UTF-8 string in wasm memory to a JS string!"),F=(F&7)<<18|O<<12|V<<6|o[c++]&63),F<65536)T+=String.fromCharCode(F);else{var J=F-65536;T+=String.fromCharCode(55296|J>>10,56320|J&1023)}}return T},Jn=(o,c)=>(I(typeof o=="number",`UTF8ToString expects a number (got ${typeof o})`),o?rn(ft,o,c):""),Zi=(o,c,m,v)=>at(`Assertion failed: ${Jn(o)}, at: `+[c?Jn(c):"unknown filename",m,v?Jn(v):"unknown function"]),On=[],kr=0,ka=o=>{var c=new Br(o);return c.get_caught()||(c.set_caught(!0),kr--),c.set_rethrown(!1),On.push(c),ec(o),Yd(o)},ys=()=>{if(!On.length)return 0;var o=On[On.length-1];return ec(o.excPtr),o.excPtr},Kn=0,xs=()=>{wt(0,0),I(On.length>0);var o=On.pop();Jh(o.excPtr),Kn=0};class Br{constructor(c){this.excPtr=c,this.ptr=c-24}set_type(c){Dt[this.ptr+4>>2]=c}get_type(){return Dt[this.ptr+4>>2]}set_destructor(c){Dt[this.ptr+8>>2]=c}get_destructor(){return Dt[this.ptr+8>>2]}set_caught(c){c=c?1:0,ot[this.ptr+12]=c}get_caught(){return ot[this.ptr+12]!=0}set_rethrown(c){c=c?1:0,ot[this.ptr+13]=c}get_rethrown(){return ot[this.ptr+13]!=0}init(c,m){this.set_adjusted_ptr(0),this.set_type(c),this.set_destructor(m)}set_adjusted_ptr(c){Dt[this.ptr+16>>2]=c}get_adjusted_ptr(){return Dt[this.ptr+16>>2]}}var zr=o=>Vd(o),yo=o=>{var c=Kn?.excPtr;if(!c)return zr(0),0;var m=new Br(c);m.set_adjusted_ptr(c);var v=m.get_type();if(!v)return zr(0),c;for(var M of o){if(M===0||M===v)break;var T=m.ptr+16;if($d(M,v,T))return zr(M),c}return zr(v),c},Lh=()=>yo([]),Uh=o=>yo([o]),Nh=(o,c)=>yo([o,c]),Ba=()=>{var o=On.pop();o||at("no exception to throw");var c=o.excPtr;throw o.get_rethrown()||(On.push(o),o.set_rethrown(!0),o.set_caught(!1),kr++),Kn=new W(c),Kn},Oh=o=>{if(o){var c=new Br(o);On.push(c),c.set_rethrown(!0),Ba()}},k=(o,c,m)=>{var v=new Br(o);throw v.init(c,m),Kn=new W(o),kr++,Kn},tt=()=>kr,lt=o=>{throw Kn||(Kn=new W(o)),Kn},rt={isAbs:o=>o.charAt(0)==="/",splitPath:o=>{var c=/^(\/?|)([\s\S]*?)((?:\.{1,2}|[^\/]+?|)(\.[^.\/]*|))(?:[\/]*)$/;return c.exec(o).slice(1)},normalizeArray:(o,c)=>{for(var m=0,v=o.length-1;v>=0;v--){var M=o[v];M==="."?o.splice(v,1):M===".."?(o.splice(v,1),m++):m&&(o.splice(v,1),m--)}if(c)for(;m;m--)o.unshift("..");return o},normalize:o=>{var c=rt.isAbs(o),m=o.slice(-1)==="/";return o=rt.normalizeArray(o.split("/").filter(v=>!!v),!c).join("/"),!o&&!c&&(o="."),o&&m&&(o+="/"),(c?"/":"")+o},dirname:o=>{var c=rt.splitPath(o),m=c[0],v=c[1];return!m&&!v?".":(v&&(v=v.slice(0,-1)),m+v)},basename:o=>o&&o.match(/([^\/]+|\/)\/*$/)[1],join:(...o)=>rt.normalize(o.join("/")),join2:(o,c)=>rt.normalize(o+"/"+c)},nt=()=>{if(s){var o=l("crypto");return c=>o.randomFillSync(c)}return c=>crypto.getRandomValues(c)},Ct=o=>{(Ct=nt())(o)},Nt={resolve:(...o)=>{for(var c="",m=!1,v=o.length-1;v>=-1&&!m;v--){var M=v>=0?o[v]:D.cwd();if(typeof M!="string")throw new TypeError("Arguments to path.resolve must be strings");if(!M)return"";c=M+"/"+c,m=rt.isAbs(M)}return c=rt.normalizeArray(c.split("/").filter(T=>!!T),!m).join("/"),(m?"/":"")+c||"."},relative:(o,c)=>{o=Nt.resolve(o).slice(1),c=Nt.resolve(c).slice(1);function m(J){for(var st=0;st<J.length&&J[st]==="";st++);for(var ut=J.length-1;ut>=0&&J[ut]==="";ut--);return st>ut?[]:J.slice(st,ut-st+1)}for(var v=m(o.split("/")),M=m(c.split("/")),T=Math.min(v.length,M.length),F=T,O=0;O<T;O++)if(v[O]!==M[O]){F=O;break}for(var V=[],O=F;O<v.length;O++)V.push("..");return V=V.concat(M.slice(F)),V.join("/")}},jt=[],Wt=o=>{for(var c=0,m=0;m<o.length;++m){var v=o.charCodeAt(m);v<=127?c++:v<=2047?c+=2:v>=55296&&v<=57343?(c+=4,++m):c+=3}return c},le=(o,c,m,v)=>{if(I(typeof o=="string",`stringToUTF8Array expects a string (got ${typeof o})`),!(v>0))return 0;for(var M=m,T=m+v-1,F=0;F<o.length;++F){var O=o.codePointAt(F);if(O<=127){if(m>=T)break;c[m++]=O}else if(O<=2047){if(m+1>=T)break;c[m++]=192|O>>6,c[m++]=128|O&63}else if(O<=65535){if(m+2>=T)break;c[m++]=224|O>>12,c[m++]=128|O>>6&63,c[m++]=128|O&63}else{if(m+3>=T)break;O>1114111&&ye("Invalid Unicode code point "+$t(O)+" encountered when serializing a JS string to a UTF-8 string in wasm memory! (Valid unicode code points should be in range 0-0x10FFFF)."),c[m++]=240|O>>18,c[m++]=128|O>>12&63,c[m++]=128|O>>6&63,c[m++]=128|O&63,F++}}return c[m]=0,m-M},he=(o,c,m)=>{var v=m>0?m:Wt(o)+1,M=new Array(v),T=le(o,M,0,M.length);return c&&(M.length=T),M},re=()=>{if(!jt.length){var o=null;if(s){var c=256,m=Buffer.alloc(c),v=0,M=process.stdin.fd;try{v=w.readSync(M,m,0,c)}catch(T){if(T.toString().includes("EOF"))v=0;else throw T}v>0&&(o=m.slice(0,v).toString("utf-8"))}else typeof window<"u"&&typeof window.prompt=="function"&&(o=window.prompt("Input: "),o!==null&&(o+=`
`));if(!o)return null;jt=he(o,!0)}return jt.shift()},pe={ttys:[],init(){},shutdown(){},register(o,c){pe.ttys[o]={input:[],output:[],ops:c},D.registerDevice(o,pe.stream_ops)},stream_ops:{open(o){var c=pe.ttys[o.node.rdev];if(!c)throw new D.ErrnoError(43);o.tty=c,o.seekable=!1},close(o){o.tty.ops.fsync(o.tty)},fsync(o){o.tty.ops.fsync(o.tty)},read(o,c,m,v,M){if(!o.tty||!o.tty.ops.get_char)throw new D.ErrnoError(60);for(var T=0,F=0;F<v;F++){var O;try{O=o.tty.ops.get_char(o.tty)}catch{throw new D.ErrnoError(29)}if(O===void 0&&T===0)throw new D.ErrnoError(6);if(O==null)break;T++,c[m+F]=O}return T&&(o.node.atime=Date.now()),T},write(o,c,m,v,M){if(!o.tty||!o.tty.ops.put_char)throw new D.ErrnoError(60);try{for(var T=0;T<v;T++)o.tty.ops.put_char(o.tty,c[m+T])}catch{throw new D.ErrnoError(29)}return v&&(o.node.mtime=o.node.ctime=Date.now()),T}},default_tty_ops:{get_char(o){return re()},put_char(o,c){c===null||c===10?(E(rn(o.output)),o.output=[]):c!=0&&o.output.push(c)},fsync(o){o.output?.length>0&&(E(rn(o.output)),o.output=[])},ioctl_tcgets(o){return{c_iflag:25856,c_oflag:5,c_cflag:191,c_lflag:35387,c_cc:[3,28,127,21,4,0,1,0,17,19,26,0,18,15,23,22,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}},ioctl_tcsets(o,c,m){return 0},ioctl_tiocgwinsz(o){return[24,80]}},default_tty1_ops:{put_char(o,c){c===null||c===10?(S(rn(o.output)),o.output=[]):c!=0&&o.output.push(c)},fsync(o){o.output?.length>0&&(S(rn(o.output)),o.output=[])}}},Ce=o=>{at("internal error: mmapAlloc called but `emscripten_builtin_memalign` native symbol not exported")},Jt={ops_table:null,mount(o){return Jt.createNode(null,"/",16895,0)},createNode(o,c,m,v){if(D.isBlkdev(m)||D.isFIFO(m))throw new D.ErrnoError(63);Jt.ops_table||={dir:{node:{getattr:Jt.node_ops.getattr,setattr:Jt.node_ops.setattr,lookup:Jt.node_ops.lookup,mknod:Jt.node_ops.mknod,rename:Jt.node_ops.rename,unlink:Jt.node_ops.unlink,rmdir:Jt.node_ops.rmdir,readdir:Jt.node_ops.readdir,symlink:Jt.node_ops.symlink},stream:{llseek:Jt.stream_ops.llseek}},file:{node:{getattr:Jt.node_ops.getattr,setattr:Jt.node_ops.setattr},stream:{llseek:Jt.stream_ops.llseek,read:Jt.stream_ops.read,write:Jt.stream_ops.write,mmap:Jt.stream_ops.mmap,msync:Jt.stream_ops.msync}},link:{node:{getattr:Jt.node_ops.getattr,setattr:Jt.node_ops.setattr,readlink:Jt.node_ops.readlink},stream:{}},chrdev:{node:{getattr:Jt.node_ops.getattr,setattr:Jt.node_ops.setattr},stream:D.chrdev_stream_ops}};var M=D.createNode(o,c,m,v);return D.isDir(M.mode)?(M.node_ops=Jt.ops_table.dir.node,M.stream_ops=Jt.ops_table.dir.stream,M.contents={}):D.isFile(M.mode)?(M.node_ops=Jt.ops_table.file.node,M.stream_ops=Jt.ops_table.file.stream,M.usedBytes=0,M.contents=null):D.isLink(M.mode)?(M.node_ops=Jt.ops_table.link.node,M.stream_ops=Jt.ops_table.link.stream):D.isChrdev(M.mode)&&(M.node_ops=Jt.ops_table.chrdev.node,M.stream_ops=Jt.ops_table.chrdev.stream),M.atime=M.mtime=M.ctime=Date.now(),o&&(o.contents[c]=M,o.atime=o.mtime=o.ctime=M.atime),M},getFileDataAsTypedArray(o){return o.contents?o.contents.subarray?o.contents.subarray(0,o.usedBytes):new Uint8Array(o.contents):new Uint8Array(0)},expandFileStorage(o,c){var m=o.contents?o.contents.length:0;if(!(m>=c)){var v=1024*1024;c=Math.max(c,m*(m<v?2:1.125)>>>0),m!=0&&(c=Math.max(c,256));var M=o.contents;o.contents=new Uint8Array(c),o.usedBytes>0&&o.contents.set(M.subarray(0,o.usedBytes),0)}},resizeFileStorage(o,c){if(o.usedBytes!=c)if(c==0)o.contents=null,o.usedBytes=0;else{var m=o.contents;o.contents=new Uint8Array(c),m&&o.contents.set(m.subarray(0,Math.min(c,o.usedBytes))),o.usedBytes=c}},node_ops:{getattr(o){var c={};return c.dev=D.isChrdev(o.mode)?o.id:1,c.ino=o.id,c.mode=o.mode,c.nlink=1,c.uid=0,c.gid=0,c.rdev=o.rdev,D.isDir(o.mode)?c.size=4096:D.isFile(o.mode)?c.size=o.usedBytes:D.isLink(o.mode)?c.size=o.link.length:c.size=0,c.atime=new Date(o.atime),c.mtime=new Date(o.mtime),c.ctime=new Date(o.ctime),c.blksize=4096,c.blocks=Math.ceil(c.size/c.blksize),c},setattr(o,c){for(let m of["mode","atime","mtime","ctime"])c[m]!=null&&(o[m]=c[m]);c.size!==void 0&&Jt.resizeFileStorage(o,c.size)},lookup(o,c){throw new D.ErrnoError(44)},mknod(o,c,m,v){return Jt.createNode(o,c,m,v)},rename(o,c,m){var v;try{v=D.lookupNode(c,m)}catch{}if(v){if(D.isDir(o.mode))for(var M in v.contents)throw new D.ErrnoError(55);D.hashRemoveNode(v)}delete o.parent.contents[o.name],c.contents[m]=o,o.name=m,c.ctime=c.mtime=o.parent.ctime=o.parent.mtime=Date.now()},unlink(o,c){delete o.contents[c],o.ctime=o.mtime=Date.now()},rmdir(o,c){var m=D.lookupNode(o,c);for(var v in m.contents)throw new D.ErrnoError(55);delete o.contents[c],o.ctime=o.mtime=Date.now()},readdir(o){return[".","..",...Object.keys(o.contents)]},symlink(o,c,m){var v=Jt.createNode(o,c,41471,0);return v.link=m,v},readlink(o){if(!D.isLink(o.mode))throw new D.ErrnoError(28);return o.link}},stream_ops:{read(o,c,m,v,M){var T=o.node.contents;if(M>=o.node.usedBytes)return 0;var F=Math.min(o.node.usedBytes-M,v);if(I(F>=0),F>8&&T.subarray)c.set(T.subarray(M,M+F),m);else for(var O=0;O<F;O++)c[m+O]=T[M+O];return F},write(o,c,m,v,M,T){if(I(!(c instanceof ArrayBuffer)),c.buffer===ot.buffer&&(T=!1),!v)return 0;var F=o.node;if(F.mtime=F.ctime=Date.now(),c.subarray&&(!F.contents||F.contents.subarray)){if(T)return I(M===0,"canOwn must imply no weird position inside the file"),F.contents=c.subarray(m,m+v),F.usedBytes=v,v;if(F.usedBytes===0&&M===0)return F.contents=c.slice(m,m+v),F.usedBytes=v,v;if(M+v<=F.usedBytes)return F.contents.set(c.subarray(m,m+v),M),v}if(Jt.expandFileStorage(F,M+v),F.contents.subarray&&c.subarray)F.contents.set(c.subarray(m,m+v),M);else for(var O=0;O<v;O++)F.contents[M+O]=c[m+O];return F.usedBytes=Math.max(F.usedBytes,M+v),v},llseek(o,c,m){var v=c;if(m===1?v+=o.position:m===2&&D.isFile(o.node.mode)&&(v+=o.node.usedBytes),v<0)throw new D.ErrnoError(28);return v},mmap(o,c,m,v,M){if(!D.isFile(o.node.mode))throw new D.ErrnoError(43);var T,F,O=o.node.contents;if(!(M&2)&&O&&O.buffer===ot.buffer)F=!1,T=O.byteOffset;else{if(F=!0,T=Ce(c),!T)throw new D.ErrnoError(48);O&&((m>0||m+c<O.length)&&(O.subarray?O=O.subarray(m,m+c):O=Array.prototype.slice.call(O,m,m+c)),ot.set(O,T))}return{ptr:T,allocated:F}},msync(o,c,m,v,M){return Jt.stream_ops.write(o,c,0,v,m,!1),0}}},Ne=async o=>{var c=await x(o);return I(c,`Loading data file "${o}" failed (no arrayBuffer).`),new Uint8Array(c)},Pe=(...o)=>D.createDataFile(...o),ce=o=>{for(var c=o;;){if(!N[o])return o;o=c+Math.random()}},Oe=[],Te=(o,c,m,v)=>{typeof Browser<"u"&&Browser.init();var M=!1;return Oe.forEach(T=>{M||T.canHandle(c)&&(T.handle(o,c,m,v),M=!0)}),M},dn=(o,c,m,v,M,T,F,O,V,J)=>{var st=c?Nt.resolve(rt.join2(o,c)):o,ut=ce(`cp ${st}`);function vt(_t){function St(se){J?.(),O||Pe(o,c,se,v,M,V),T?.(),bt(ut)}Te(_t,st,St,()=>{F?.(),bt(ut)})||St(_t)}mt(ut),typeof m=="string"?Ne(m).then(vt,F):vt(m)},dr=o=>{var c={r:0,"r+":2,w:577,"w+":578,a:1089,"a+":1090},m=c[o];if(typeof m>"u")throw new Error(`Unknown file open mode: ${o}`);return m},sn=(o,c)=>{var m=0;return o&&(m|=365),c&&(m|=146),m},Vr=o=>Jn(zd(o)),ke={EPERM:63,ENOENT:44,ESRCH:71,EINTR:27,EIO:29,ENXIO:60,E2BIG:1,ENOEXEC:45,EBADF:8,ECHILD:12,EAGAIN:6,EWOULDBLOCK:6,ENOMEM:48,EACCES:2,EFAULT:21,ENOTBLK:105,EBUSY:10,EEXIST:20,EXDEV:75,ENODEV:43,ENOTDIR:54,EISDIR:31,EINVAL:28,ENFILE:41,EMFILE:33,ENOTTY:59,ETXTBSY:74,EFBIG:22,ENOSPC:51,ESPIPE:70,EROFS:69,EMLINK:34,EPIPE:64,EDOM:18,ERANGE:68,ENOMSG:49,EIDRM:24,ECHRNG:106,EL2NSYNC:156,EL3HLT:107,EL3RST:108,ELNRNG:109,EUNATCH:110,ENOCSI:111,EL2HLT:112,EDEADLK:16,ENOLCK:46,EBADE:113,EBADR:114,EXFULL:115,ENOANO:104,EBADRQC:103,EBADSLT:102,EDEADLOCK:16,EBFONT:101,ENOSTR:100,ENODATA:116,ETIME:117,ENOSR:118,ENONET:119,ENOPKG:120,EREMOTE:121,ENOLINK:47,EADV:122,ESRMNT:123,ECOMM:124,EPROTO:65,EMULTIHOP:36,EDOTDOT:125,EBADMSG:9,ENOTUNIQ:126,EBADFD:127,EREMCHG:128,ELIBACC:129,ELIBBAD:130,ELIBSCN:131,ELIBMAX:132,ELIBEXEC:133,ENOSYS:52,ENOTEMPTY:55,ENAMETOOLONG:37,ELOOP:32,EOPNOTSUPP:138,EPFNOSUPPORT:139,ECONNRESET:15,ENOBUFS:42,EAFNOSUPPORT:5,EPROTOTYPE:67,ENOTSOCK:57,ENOPROTOOPT:50,ESHUTDOWN:140,ECONNREFUSED:14,EADDRINUSE:3,ECONNABORTED:13,ENETUNREACH:40,ENETDOWN:38,ETIMEDOUT:73,EHOSTDOWN:142,EHOSTUNREACH:23,EINPROGRESS:26,EALREADY:7,EDESTADDRREQ:17,EMSGSIZE:35,EPROTONOSUPPORT:66,ESOCKTNOSUPPORT:137,EADDRNOTAVAIL:4,ENETRESET:39,EISCONN:30,ENOTCONN:53,ETOOMANYREFS:141,EUSERS:136,EDQUOT:19,ESTALE:72,ENOTSUP:138,ENOMEDIUM:148,EILSEQ:25,EOVERFLOW:61,ECANCELED:11,ENOTRECOVERABLE:56,EOWNERDEAD:62,ESTRPIPE:135},D={root:null,mounts:[],devices:{},streams:[],nextInode:1,nameTable:null,currentPath:"/",initialized:!1,ignorePermissions:!0,filesystems:null,syncFSRequests:0,readFiles:{},ErrnoError:class extends Error{name="ErrnoError";constructor(o){super(Ht?Vr(o):""),this.errno=o;for(var c in ke)if(ke[c]===o){this.code=c;break}}},FSStream:class{shared={};get object(){return this.node}set object(o){this.node=o}get isRead(){return(this.flags&2097155)!==1}get isWrite(){return(this.flags&2097155)!==0}get isAppend(){return this.flags&1024}get flags(){return this.shared.flags}set flags(o){this.shared.flags=o}get position(){return this.shared.position}set position(o){this.shared.position=o}},FSNode:class{node_ops={};stream_ops={};readMode=365;writeMode=146;mounted=null;constructor(o,c,m,v){o||(o=this),this.parent=o,this.mount=o.mount,this.id=D.nextInode++,this.name=c,this.mode=m,this.rdev=v,this.atime=this.mtime=this.ctime=Date.now()}get read(){return(this.mode&this.readMode)===this.readMode}set read(o){o?this.mode|=this.readMode:this.mode&=~this.readMode}get write(){return(this.mode&this.writeMode)===this.writeMode}set write(o){o?this.mode|=this.writeMode:this.mode&=~this.writeMode}get isFolder(){return D.isDir(this.mode)}get isDevice(){return D.isChrdev(this.mode)}},lookupPath(o,c={}){if(!o)throw new D.ErrnoError(44);c.follow_mount??=!0,rt.isAbs(o)||(o=D.cwd()+"/"+o);t:for(var m=0;m<40;m++){for(var v=o.split("/").filter(J=>!!J),M=D.root,T="/",F=0;F<v.length;F++){var O=F===v.length-1;if(O&&c.parent)break;if(v[F]!=="."){if(v[F]===".."){if(T=rt.dirname(T),D.isRoot(M)){o=T+"/"+v.slice(F+1).join("/");continue t}else M=M.parent;continue}T=rt.join2(T,v[F]);try{M=D.lookupNode(M,v[F])}catch(J){if(J?.errno===44&&O&&c.noent_okay)return{path:T};throw J}if(D.isMountpoint(M)&&(!O||c.follow_mount)&&(M=M.mounted.root),D.isLink(M.mode)&&(!O||c.follow)){if(!M.node_ops.readlink)throw new D.ErrnoError(52);var V=M.node_ops.readlink(M);rt.isAbs(V)||(V=rt.dirname(T)+"/"+V),o=V+"/"+v.slice(F+1).join("/");continue t}}}return{path:T,node:M}}throw new D.ErrnoError(32)},getPath(o){for(var c;;){if(D.isRoot(o)){var m=o.mount.mountpoint;return c?m[m.length-1]!=="/"?`${m}/${c}`:m+c:m}c=c?`${o.name}/${c}`:o.name,o=o.parent}},hashName(o,c){for(var m=0,v=0;v<c.length;v++)m=(m<<5)-m+c.charCodeAt(v)|0;return(o+m>>>0)%D.nameTable.length},hashAddNode(o){var c=D.hashName(o.parent.id,o.name);o.name_next=D.nameTable[c],D.nameTable[c]=o},hashRemoveNode(o){var c=D.hashName(o.parent.id,o.name);if(D.nameTable[c]===o)D.nameTable[c]=o.name_next;else for(var m=D.nameTable[c];m;){if(m.name_next===o){m.name_next=o.name_next;break}m=m.name_next}},lookupNode(o,c){var m=D.mayLookup(o);if(m)throw new D.ErrnoError(m);for(var v=D.hashName(o.id,c),M=D.nameTable[v];M;M=M.name_next){var T=M.name;if(M.parent.id===o.id&&T===c)return M}return D.lookup(o,c)},createNode(o,c,m,v){I(typeof o=="object");var M=new D.FSNode(o,c,m,v);return D.hashAddNode(M),M},destroyNode(o){D.hashRemoveNode(o)},isRoot(o){return o===o.parent},isMountpoint(o){return!!o.mounted},isFile(o){return(o&61440)===32768},isDir(o){return(o&61440)===16384},isLink(o){return(o&61440)===40960},isChrdev(o){return(o&61440)===8192},isBlkdev(o){return(o&61440)===24576},isFIFO(o){return(o&61440)===4096},isSocket(o){return(o&49152)===49152},flagsToPermissionString(o){var c=["r","w","rw"][o&3];return o&512&&(c+="w"),c},nodePermissions(o,c){return D.ignorePermissions?0:c.includes("r")&&!(o.mode&292)||c.includes("w")&&!(o.mode&146)||c.includes("x")&&!(o.mode&73)?2:0},mayLookup(o){if(!D.isDir(o.mode))return 54;var c=D.nodePermissions(o,"x");return c||(o.node_ops.lookup?0:2)},mayCreate(o,c){if(!D.isDir(o.mode))return 54;try{var m=D.lookupNode(o,c);return 20}catch{}return D.nodePermissions(o,"wx")},mayDelete(o,c,m){var v;try{v=D.lookupNode(o,c)}catch(T){return T.errno}var M=D.nodePermissions(o,"wx");if(M)return M;if(m){if(!D.isDir(v.mode))return 54;if(D.isRoot(v)||D.getPath(v)===D.cwd())return 10}else if(D.isDir(v.mode))return 31;return 0},mayOpen(o,c){return o?D.isLink(o.mode)?32:D.isDir(o.mode)&&(D.flagsToPermissionString(c)!=="r"||c&576)?31:D.nodePermissions(o,D.flagsToPermissionString(c)):44},checkOpExists(o,c){if(!o)throw new D.ErrnoError(c);return o},MAX_OPEN_FDS:4096,nextfd(){for(var o=0;o<=D.MAX_OPEN_FDS;o++)if(!D.streams[o])return o;throw new D.ErrnoError(33)},getStreamChecked(o){var c=D.getStream(o);if(!c)throw new D.ErrnoError(8);return c},getStream:o=>D.streams[o],createStream(o,c=-1){return I(c>=-1),o=Object.assign(new D.FSStream,o),c==-1&&(c=D.nextfd()),o.fd=c,D.streams[c]=o,o},closeStream(o){D.streams[o]=null},dupStream(o,c=-1){var m=D.createStream(o,c);return m.stream_ops?.dup?.(m),m},doSetAttr(o,c,m){var v=o?.stream_ops.setattr,M=v?o:c;v??=c.node_ops.setattr,D.checkOpExists(v,63),v(M,m)},chrdev_stream_ops:{open(o){var c=D.getDevice(o.node.rdev);o.stream_ops=c.stream_ops,o.stream_ops.open?.(o)},llseek(){throw new D.ErrnoError(70)}},major:o=>o>>8,minor:o=>o&255,makedev:(o,c)=>o<<8|c,registerDevice(o,c){D.devices[o]={stream_ops:c}},getDevice:o=>D.devices[o],getMounts(o){for(var c=[],m=[o];m.length;){var v=m.pop();c.push(v),m.push(...v.mounts)}return c},syncfs(o,c){typeof o=="function"&&(c=o,o=!1),D.syncFSRequests++,D.syncFSRequests>1&&S(`warning: ${D.syncFSRequests} FS.syncfs operations in flight at once, probably just doing extra work`);var m=D.getMounts(D.root.mount),v=0;function M(F){return I(D.syncFSRequests>0),D.syncFSRequests--,c(F)}function T(F){if(F)return T.errored?void 0:(T.errored=!0,M(F));++v>=m.length&&M(null)}m.forEach(F=>{if(!F.type.syncfs)return T(null);F.type.syncfs(F,o,T)})},mount(o,c,m){if(typeof o=="string")throw o;var v=m==="/",M=!m,T;if(v&&D.root)throw new D.ErrnoError(10);if(!v&&!M){var F=D.lookupPath(m,{follow_mount:!1});if(m=F.path,T=F.node,D.isMountpoint(T))throw new D.ErrnoError(10);if(!D.isDir(T.mode))throw new D.ErrnoError(54)}var O={type:o,opts:c,mountpoint:m,mounts:[]},V=o.mount(O);return V.mount=O,O.root=V,v?D.root=V:T&&(T.mounted=O,T.mount&&T.mount.mounts.push(O)),V},unmount(o){var c=D.lookupPath(o,{follow_mount:!1});if(!D.isMountpoint(c.node))throw new D.ErrnoError(28);var m=c.node,v=m.mounted,M=D.getMounts(v);Object.keys(D.nameTable).forEach(F=>{for(var O=D.nameTable[F];O;){var V=O.name_next;M.includes(O.mount)&&D.destroyNode(O),O=V}}),m.mounted=null;var T=m.mount.mounts.indexOf(v);I(T!==-1),m.mount.mounts.splice(T,1)},lookup(o,c){return o.node_ops.lookup(o,c)},mknod(o,c,m){var v=D.lookupPath(o,{parent:!0}),M=v.node,T=rt.basename(o);if(!T)throw new D.ErrnoError(28);if(T==="."||T==="..")throw new D.ErrnoError(20);var F=D.mayCreate(M,T);if(F)throw new D.ErrnoError(F);if(!M.node_ops.mknod)throw new D.ErrnoError(63);return M.node_ops.mknod(M,T,c,m)},statfs(o){return D.statfsNode(D.lookupPath(o,{follow:!0}).node)},statfsStream(o){return D.statfsNode(o.node)},statfsNode(o){var c={bsize:4096,frsize:4096,blocks:1e6,bfree:5e5,bavail:5e5,files:D.nextInode,ffree:D.nextInode-1,fsid:42,flags:2,namelen:255};return o.node_ops.statfs&&Object.assign(c,o.node_ops.statfs(o.mount.opts.root)),c},create(o,c=438){return c&=4095,c|=32768,D.mknod(o,c,0)},mkdir(o,c=511){return c&=1023,c|=16384,D.mknod(o,c,0)},mkdirTree(o,c){var m=o.split("/"),v="";for(var M of m)if(M){(v||rt.isAbs(o))&&(v+="/"),v+=M;try{D.mkdir(v,c)}catch(T){if(T.errno!=20)throw T}}},mkdev(o,c,m){return typeof m>"u"&&(m=c,c=438),c|=8192,D.mknod(o,c,m)},symlink(o,c){if(!Nt.resolve(o))throw new D.ErrnoError(44);var m=D.lookupPath(c,{parent:!0}),v=m.node;if(!v)throw new D.ErrnoError(44);var M=rt.basename(c),T=D.mayCreate(v,M);if(T)throw new D.ErrnoError(T);if(!v.node_ops.symlink)throw new D.ErrnoError(63);return v.node_ops.symlink(v,M,o)},rename(o,c){var m=rt.dirname(o),v=rt.dirname(c),M=rt.basename(o),T=rt.basename(c),F,O,V;if(F=D.lookupPath(o,{parent:!0}),O=F.node,F=D.lookupPath(c,{parent:!0}),V=F.node,!O||!V)throw new D.ErrnoError(44);if(O.mount!==V.mount)throw new D.ErrnoError(75);var J=D.lookupNode(O,M),st=Nt.relative(o,v);if(st.charAt(0)!==".")throw new D.ErrnoError(28);if(st=Nt.relative(c,m),st.charAt(0)!==".")throw new D.ErrnoError(55);var ut;try{ut=D.lookupNode(V,T)}catch{}if(J!==ut){var vt=D.isDir(J.mode),_t=D.mayDelete(O,M,vt);if(_t)throw new D.ErrnoError(_t);if(_t=ut?D.mayDelete(V,T,vt):D.mayCreate(V,T),_t)throw new D.ErrnoError(_t);if(!O.node_ops.rename)throw new D.ErrnoError(63);if(D.isMountpoint(J)||ut&&D.isMountpoint(ut))throw new D.ErrnoError(10);if(V!==O&&(_t=D.nodePermissions(O,"w"),_t))throw new D.ErrnoError(_t);D.hashRemoveNode(J);try{O.node_ops.rename(J,V,T),J.parent=V}catch(St){throw St}finally{D.hashAddNode(J)}}},rmdir(o){var c=D.lookupPath(o,{parent:!0}),m=c.node,v=rt.basename(o),M=D.lookupNode(m,v),T=D.mayDelete(m,v,!0);if(T)throw new D.ErrnoError(T);if(!m.node_ops.rmdir)throw new D.ErrnoError(63);if(D.isMountpoint(M))throw new D.ErrnoError(10);m.node_ops.rmdir(m,v),D.destroyNode(M)},readdir(o){var c=D.lookupPath(o,{follow:!0}),m=c.node,v=D.checkOpExists(m.node_ops.readdir,54);return v(m)},unlink(o){var c=D.lookupPath(o,{parent:!0}),m=c.node;if(!m)throw new D.ErrnoError(44);var v=rt.basename(o),M=D.lookupNode(m,v),T=D.mayDelete(m,v,!1);if(T)throw new D.ErrnoError(T);if(!m.node_ops.unlink)throw new D.ErrnoError(63);if(D.isMountpoint(M))throw new D.ErrnoError(10);m.node_ops.unlink(m,v),D.destroyNode(M)},readlink(o){var c=D.lookupPath(o),m=c.node;if(!m)throw new D.ErrnoError(44);if(!m.node_ops.readlink)throw new D.ErrnoError(28);return m.node_ops.readlink(m)},stat(o,c){var m=D.lookupPath(o,{follow:!c}),v=m.node,M=D.checkOpExists(v.node_ops.getattr,63);return M(v)},fstat(o){var c=D.getStreamChecked(o),m=c.node,v=c.stream_ops.getattr,M=v?c:m;return v??=m.node_ops.getattr,D.checkOpExists(v,63),v(M)},lstat(o){return D.stat(o,!0)},doChmod(o,c,m,v){D.doSetAttr(o,c,{mode:m&4095|c.mode&-4096,ctime:Date.now(),dontFollow:v})},chmod(o,c,m){var v;if(typeof o=="string"){var M=D.lookupPath(o,{follow:!m});v=M.node}else v=o;D.doChmod(null,v,c,m)},lchmod(o,c){D.chmod(o,c,!0)},fchmod(o,c){var m=D.getStreamChecked(o);D.doChmod(m,m.node,c,!1)},doChown(o,c,m){D.doSetAttr(o,c,{timestamp:Date.now(),dontFollow:m})},chown(o,c,m,v){var M;if(typeof o=="string"){var T=D.lookupPath(o,{follow:!v});M=T.node}else M=o;D.doChown(null,M,v)},lchown(o,c,m){D.chown(o,c,m,!0)},fchown(o,c,m){var v=D.getStreamChecked(o);D.doChown(v,v.node,!1)},doTruncate(o,c,m){if(D.isDir(c.mode))throw new D.ErrnoError(31);if(!D.isFile(c.mode))throw new D.ErrnoError(28);var v=D.nodePermissions(c,"w");if(v)throw new D.ErrnoError(v);D.doSetAttr(o,c,{size:m,timestamp:Date.now()})},truncate(o,c){if(c<0)throw new D.ErrnoError(28);var m;if(typeof o=="string"){var v=D.lookupPath(o,{follow:!0});m=v.node}else m=o;D.doTruncate(null,m,c)},ftruncate(o,c){var m=D.getStreamChecked(o);if(c<0||(m.flags&2097155)===0)throw new D.ErrnoError(28);D.doTruncate(m,m.node,c)},utime(o,c,m){var v=D.lookupPath(o,{follow:!0}),M=v.node,T=D.checkOpExists(M.node_ops.setattr,63);T(M,{atime:c,mtime:m})},open(o,c,m=438){if(o==="")throw new D.ErrnoError(44);c=typeof c=="string"?dr(c):c,c&64?m=m&4095|32768:m=0;var v,M;if(typeof o=="object")v=o;else{M=o.endsWith("/");var T=D.lookupPath(o,{follow:!(c&131072),noent_okay:!0});v=T.node,o=T.path}var F=!1;if(c&64)if(v){if(c&128)throw new D.ErrnoError(20)}else{if(M)throw new D.ErrnoError(31);v=D.mknod(o,m|511,0),F=!0}if(!v)throw new D.ErrnoError(44);if(D.isChrdev(v.mode)&&(c&=-513),c&65536&&!D.isDir(v.mode))throw new D.ErrnoError(54);if(!F){var O=D.mayOpen(v,c);if(O)throw new D.ErrnoError(O)}c&512&&!F&&D.truncate(v,0),c&=-131713;var V=D.createStream({node:v,path:D.getPath(v),flags:c,seekable:!0,position:0,stream_ops:v.stream_ops,ungotten:[],error:!1});return V.stream_ops.open&&V.stream_ops.open(V),F&&D.chmod(v,m&511),e.logReadFiles&&!(c&1)&&(o in D.readFiles||(D.readFiles[o]=1)),V},close(o){if(D.isClosed(o))throw new D.ErrnoError(8);o.getdents&&(o.getdents=null);try{o.stream_ops.close&&o.stream_ops.close(o)}catch(c){throw c}finally{D.closeStream(o.fd)}o.fd=null},isClosed(o){return o.fd===null},llseek(o,c,m){if(D.isClosed(o))throw new D.ErrnoError(8);if(!o.seekable||!o.stream_ops.llseek)throw new D.ErrnoError(70);if(m!=0&&m!=1&&m!=2)throw new D.ErrnoError(28);return o.position=o.stream_ops.llseek(o,c,m),o.ungotten=[],o.position},read(o,c,m,v,M){if(I(m>=0),v<0||M<0)throw new D.ErrnoError(28);if(D.isClosed(o))throw new D.ErrnoError(8);if((o.flags&2097155)===1)throw new D.ErrnoError(8);if(D.isDir(o.node.mode))throw new D.ErrnoError(31);if(!o.stream_ops.read)throw new D.ErrnoError(28);var T=typeof M<"u";if(!T)M=o.position;else if(!o.seekable)throw new D.ErrnoError(70);var F=o.stream_ops.read(o,c,m,v,M);return T||(o.position+=F),F},write(o,c,m,v,M,T){if(I(m>=0),v<0||M<0)throw new D.ErrnoError(28);if(D.isClosed(o))throw new D.ErrnoError(8);if((o.flags&2097155)===0)throw new D.ErrnoError(8);if(D.isDir(o.node.mode))throw new D.ErrnoError(31);if(!o.stream_ops.write)throw new D.ErrnoError(28);o.seekable&&o.flags&1024&&D.llseek(o,0,2);var F=typeof M<"u";if(!F)M=o.position;else if(!o.seekable)throw new D.ErrnoError(70);var O=o.stream_ops.write(o,c,m,v,M,T);return F||(o.position+=O),O},mmap(o,c,m,v,M){if((v&2)!==0&&(M&2)===0&&(o.flags&2097155)!==2)throw new D.ErrnoError(2);if((o.flags&2097155)===1)throw new D.ErrnoError(2);if(!o.stream_ops.mmap)throw new D.ErrnoError(43);if(!c)throw new D.ErrnoError(28);return o.stream_ops.mmap(o,c,m,v,M)},msync(o,c,m,v,M){return I(m>=0),o.stream_ops.msync?o.stream_ops.msync(o,c,m,v,M):0},ioctl(o,c,m){if(!o.stream_ops.ioctl)throw new D.ErrnoError(59);return o.stream_ops.ioctl(o,c,m)},readFile(o,c={}){if(c.flags=c.flags||0,c.encoding=c.encoding||"binary",c.encoding!=="utf8"&&c.encoding!=="binary")throw new Error(`Invalid encoding type "${c.encoding}"`);var m=D.open(o,c.flags),v=D.stat(o),M=v.size,T=new Uint8Array(M);return D.read(m,T,0,M,0),c.encoding==="utf8"&&(T=rn(T)),D.close(m),T},writeFile(o,c,m={}){m.flags=m.flags||577;var v=D.open(o,m.flags,m.mode);if(typeof c=="string"&&(c=new Uint8Array(he(c,!0))),ArrayBuffer.isView(c))D.write(v,c,0,c.byteLength,void 0,m.canOwn);else throw new Error("Unsupported data type");D.close(v)},cwd:()=>D.currentPath,chdir(o){var c=D.lookupPath(o,{follow:!0});if(c.node===null)throw new D.ErrnoError(44);if(!D.isDir(c.node.mode))throw new D.ErrnoError(54);var m=D.nodePermissions(c.node,"x");if(m)throw new D.ErrnoError(m);D.currentPath=c.path},createDefaultDirectories(){D.mkdir("/tmp"),D.mkdir("/home"),D.mkdir("/home/web_user")},createDefaultDevices(){D.mkdir("/dev"),D.registerDevice(D.makedev(1,3),{read:()=>0,write:(v,M,T,F,O)=>F,llseek:()=>0}),D.mkdev("/dev/null",D.makedev(1,3)),pe.register(D.makedev(5,0),pe.default_tty_ops),pe.register(D.makedev(6,0),pe.default_tty1_ops),D.mkdev("/dev/tty",D.makedev(5,0)),D.mkdev("/dev/tty1",D.makedev(6,0));var o=new Uint8Array(1024),c=0,m=()=>(c===0&&(Ct(o),c=o.byteLength),o[--c]);D.createDevice("/dev","random",m),D.createDevice("/dev","urandom",m),D.mkdir("/dev/shm"),D.mkdir("/dev/shm/tmp")},createSpecialDirectories(){D.mkdir("/proc");var o=D.mkdir("/proc/self");D.mkdir("/proc/self/fd"),D.mount({mount(){var c=D.createNode(o,"fd",16895,73);return c.stream_ops={llseek:Jt.stream_ops.llseek},c.node_ops={lookup(m,v){var M=+v,T=D.getStreamChecked(M),F={parent:null,mount:{mountpoint:"fake"},node_ops:{readlink:()=>T.path},id:M+1};return F.parent=F,F},readdir(){return Array.from(D.streams.entries()).filter(([m,v])=>v).map(([m,v])=>m.toString())}},c}},{},"/proc/self/fd")},createStandardStreams(o,c,m){o?D.createDevice("/dev","stdin",o):D.symlink("/dev/tty","/dev/stdin"),c?D.createDevice("/dev","stdout",null,c):D.symlink("/dev/tty","/dev/stdout"),m?D.createDevice("/dev","stderr",null,m):D.symlink("/dev/tty1","/dev/stderr");var v=D.open("/dev/stdin",0),M=D.open("/dev/stdout",1),T=D.open("/dev/stderr",1);I(v.fd===0,`invalid handle for stdin (${v.fd})`),I(M.fd===1,`invalid handle for stdout (${M.fd})`),I(T.fd===2,`invalid handle for stderr (${T.fd})`)},staticInit(){D.nameTable=new Array(4096),D.mount(Jt,{},"/"),D.createDefaultDirectories(),D.createDefaultDevices(),D.createSpecialDirectories(),D.filesystems={MEMFS:Jt}},init(o,c,m){I(!D.initialized,"FS.init was previously called. If you want to initialize later with custom parameters, remove any earlier calls (note that one is automatically added to the generated code)"),D.initialized=!0,o??=e.stdin,c??=e.stdout,m??=e.stderr,D.createStandardStreams(o,c,m)},quit(){D.initialized=!1,jh(0);for(var o of D.streams)o&&D.close(o)},findObject(o,c){var m=D.analyzePath(o,c);return m.exists?m.object:null},analyzePath(o,c){try{var m=D.lookupPath(o,{follow:!c});o=m.path}catch{}var v={isRoot:!1,exists:!1,error:0,name:null,path:null,object:null,parentExists:!1,parentPath:null,parentObject:null};try{var m=D.lookupPath(o,{parent:!0});v.parentExists=!0,v.parentPath=m.path,v.parentObject=m.node,v.name=rt.basename(o),m=D.lookupPath(o,{follow:!c}),v.exists=!0,v.path=m.path,v.object=m.node,v.name=m.node.name,v.isRoot=m.path==="/"}catch(M){v.error=M.errno}return v},createPath(o,c,m,v){o=typeof o=="string"?o:D.getPath(o);for(var M=c.split("/").reverse();M.length;){var T=M.pop();if(T){var F=rt.join2(o,T);try{D.mkdir(F)}catch(O){if(O.errno!=20)throw O}o=F}}return F},createFile(o,c,m,v,M){var T=rt.join2(typeof o=="string"?o:D.getPath(o),c),F=sn(v,M);return D.create(T,F)},createDataFile(o,c,m,v,M,T){var F=c;o&&(o=typeof o=="string"?o:D.getPath(o),F=c?rt.join2(o,c):o);var O=sn(v,M),V=D.create(F,O);if(m){if(typeof m=="string"){for(var J=new Array(m.length),st=0,ut=m.length;st<ut;++st)J[st]=m.charCodeAt(st);m=J}D.chmod(V,O|146);var vt=D.open(V,577);D.write(vt,m,0,m.length,0,T),D.close(vt),D.chmod(V,O)}},createDevice(o,c,m,v){var M=rt.join2(typeof o=="string"?o:D.getPath(o),c),T=sn(!!m,!!v);D.createDevice.major??=64;var F=D.makedev(D.createDevice.major++,0);return D.registerDevice(F,{open(O){O.seekable=!1},close(O){v?.buffer?.length&&v(10)},read(O,V,J,st,ut){for(var vt=0,_t=0;_t<st;_t++){var St;try{St=m()}catch{throw new D.ErrnoError(29)}if(St===void 0&&vt===0)throw new D.ErrnoError(6);if(St==null)break;vt++,V[J+_t]=St}return vt&&(O.node.atime=Date.now()),vt},write(O,V,J,st,ut){for(var vt=0;vt<st;vt++)try{v(V[J+vt])}catch{throw new D.ErrnoError(29)}return st&&(O.node.mtime=O.node.ctime=Date.now()),vt}}),D.mkdev(M,T,F)},forceLoadFile(o){if(o.isDevice||o.isFolder||o.link||o.contents)return!0;if(typeof XMLHttpRequest<"u")throw new Error("Lazy loading should have been performed (contents set) in createLazyFile, but it was not. Lazy loading only works in web workers. Use --embed-file or --preload-file in emcc on the main thread.");try{o.contents=b(o.url),o.usedBytes=o.contents.length}catch{throw new D.ErrnoError(29)}},createLazyFile(o,c,m,v,M){class T{lengthKnown=!1;chunks=[];get(_t){if(!(_t>this.length-1||_t<0)){var St=_t%this.chunkSize,se=_t/this.chunkSize|0;return this.getter(se)[St]}}setDataGetter(_t){this.getter=_t}cacheLength(){var _t=new XMLHttpRequest;if(_t.open("HEAD",m,!1),_t.send(null),!(_t.status>=200&&_t.status<300||_t.status===304))throw new Error("Couldn't load "+m+". Status: "+_t.status);var St=Number(_t.getResponseHeader("Content-length")),se,Me=(se=_t.getResponseHeader("Accept-Ranges"))&&se==="bytes",be=(se=_t.getResponseHeader("Content-Encoding"))&&se==="gzip",Ve=1024*1024;Me||(Ve=St);var Re=(an,kn)=>{if(an>kn)throw new Error("invalid range ("+an+", "+kn+") or no bytes requested!");if(kn>St-1)throw new Error("only "+St+" bytes available! programmer error!");var Be=new XMLHttpRequest;if(Be.open("GET",m,!1),St!==Ve&&Be.setRequestHeader("Range","bytes="+an+"-"+kn),Be.responseType="arraybuffer",Be.overrideMimeType&&Be.overrideMimeType("text/plain; charset=x-user-defined"),Be.send(null),!(Be.status>=200&&Be.status<300||Be.status===304))throw new Error("Couldn't load "+m+". Status: "+Be.status);return Be.response!==void 0?new Uint8Array(Be.response||[]):he(Be.responseText||"",!0)},In=this;In.setDataGetter(an=>{var kn=an*Ve,Be=(an+1)*Ve-1;if(Be=Math.min(Be,St-1),typeof In.chunks[an]>"u"&&(In.chunks[an]=Re(kn,Be)),typeof In.chunks[an]>"u")throw new Error("doXHR failed!");return In.chunks[an]}),(be||!St)&&(Ve=St=1,St=this.getter(0).length,Ve=St,E("LazyFiles on gzip forces download of the whole file when length is accessed")),this._length=St,this._chunkSize=Ve,this.lengthKnown=!0}get length(){return this.lengthKnown||this.cacheLength(),this._length}get chunkSize(){return this.lengthKnown||this.cacheLength(),this._chunkSize}}if(typeof XMLHttpRequest<"u"){if(!r)throw"Cannot do synchronous binary XHRs outside webworkers in modern browsers. Use --embed-file or --preload-file in emcc";var F=new T,O={isDevice:!1,contents:F}}else var O={isDevice:!1,url:m};var V=D.createFile(o,c,O,v,M);O.contents?V.contents=O.contents:O.url&&(V.contents=null,V.url=O.url),Object.defineProperties(V,{usedBytes:{get:function(){return this.contents.length}}});var J={},st=Object.keys(V.stream_ops);st.forEach(vt=>{var _t=V.stream_ops[vt];J[vt]=(...St)=>(D.forceLoadFile(V),_t(...St))});function ut(vt,_t,St,se,Me){var be=vt.node.contents;if(Me>=be.length)return 0;var Ve=Math.min(be.length-Me,se);if(I(Ve>=0),be.slice)for(var Re=0;Re<Ve;Re++)_t[St+Re]=be[Me+Re];else for(var Re=0;Re<Ve;Re++)_t[St+Re]=be.get(Me+Re);return Ve}return J.read=(vt,_t,St,se,Me)=>(D.forceLoadFile(V),ut(vt,_t,St,se,Me)),J.mmap=(vt,_t,St,se,Me)=>{D.forceLoadFile(V);var be=Ce(_t);if(!be)throw new D.ErrnoError(48);return ut(vt,ot,be,_t,St),{ptr:be,allocated:!0}},V.stream_ops=J,V},absolutePath(){at("FS.absolutePath has been removed; use PATH_FS.resolve instead")},createFolder(){at("FS.createFolder has been removed; use FS.mkdir instead")},createLink(){at("FS.createLink has been removed; use FS.symlink instead")},joinPath(){at("FS.joinPath has been removed; use PATH.join instead")},mmapAlloc(){at("FS.mmapAlloc has been replaced by the top level function mmapAlloc")},standardizePath(){at("FS.standardizePath has been removed; use PATH.normalize instead")}},Se={DEFAULT_POLLMASK:5,calculateAt(o,c,m){if(rt.isAbs(c))return c;var v;if(o===-100)v=D.cwd();else{var M=Se.getStreamFromFD(o);v=M.path}if(c.length==0){if(!m)throw new D.ErrnoError(44);return v}return v+"/"+c},writeStat(o,c){dt[o>>2]=c.dev,dt[o+4>>2]=c.mode,Dt[o+8>>2]=c.nlink,dt[o+12>>2]=c.uid,dt[o+16>>2]=c.gid,dt[o+20>>2]=c.rdev,Xt[o+24>>3]=BigInt(c.size),dt[o+32>>2]=4096,dt[o+36>>2]=c.blocks;var m=c.atime.getTime(),v=c.mtime.getTime(),M=c.ctime.getTime();return Xt[o+40>>3]=BigInt(Math.floor(m/1e3)),Dt[o+48>>2]=m%1e3*1e3*1e3,Xt[o+56>>3]=BigInt(Math.floor(v/1e3)),Dt[o+64>>2]=v%1e3*1e3*1e3,Xt[o+72>>3]=BigInt(Math.floor(M/1e3)),Dt[o+80>>2]=M%1e3*1e3*1e3,Xt[o+88>>3]=BigInt(c.ino),0},writeStatFs(o,c){dt[o+4>>2]=c.bsize,dt[o+40>>2]=c.bsize,dt[o+8>>2]=c.blocks,dt[o+12>>2]=c.bfree,dt[o+16>>2]=c.bavail,dt[o+20>>2]=c.files,dt[o+24>>2]=c.ffree,dt[o+28>>2]=c.fsid,dt[o+44>>2]=c.flags,dt[o+36>>2]=c.namelen},doMsync(o,c,m,v,M){if(!D.isFile(c.node.mode))throw new D.ErrnoError(43);if(v&2)return 0;var T=ft.slice(o,o+m);D.msync(c,T,M,m,v)},getStreamFromFD(o){var c=D.getStreamChecked(o);return c},varargs:void 0,getStr(o){var c=Jn(o);return c}};function on(o,c,m){try{var v=Se.getStreamFromFD(o);if(I(!m),v.fd===c)return-28;if(c<0||c>=D.MAX_OPEN_FDS)return-8;var M=D.getStream(c);return M&&D.close(M),D.dupStream(v,c).fd}catch(T){if(typeof D>"u"||T.name!=="ErrnoError")throw T;return-T.errno}}var qe=()=>{I(Se.varargs!=null);var o=dt[+Se.varargs>>2];return Se.varargs+=4,o},Ii=qe;function Ji(o,c,m){Se.varargs=m;try{var v=Se.getStreamFromFD(o);switch(c){case 0:{var M=qe();if(M<0)return-28;for(;D.streams[M];)M++;var T;return T=D.dupStream(v,M),T.fd}case 1:case 2:return 0;case 3:return v.flags;case 4:{var M=qe();return v.flags|=M,0}case 12:{var M=Ii(),F=0;return kt[M+F>>1]=2,0}case 13:case 14:return 0}return-28}catch(O){if(typeof D>"u"||O.name!=="ErrnoError")throw O;return-O.errno}}function x0(o,c){try{return Se.writeStat(c,D.fstat(o))}catch(m){if(typeof D>"u"||m.name!=="ErrnoError")throw m;return-m.errno}}function b0(o,c,m){Se.varargs=m;try{var v=Se.getStreamFromFD(o);switch(c){case 21509:return v.tty?0:-59;case 21505:{if(!v.tty)return-59;if(v.tty.ops.ioctl_tcgets){var M=v.tty.ops.ioctl_tcgets(v),T=Ii();dt[T>>2]=M.c_iflag||0,dt[T+4>>2]=M.c_oflag||0,dt[T+8>>2]=M.c_cflag||0,dt[T+12>>2]=M.c_lflag||0;for(var F=0;F<32;F++)ot[T+F+17]=M.c_cc[F]||0;return 0}return 0}case 21510:case 21511:case 21512:return v.tty?0:-59;case 21506:case 21507:case 21508:{if(!v.tty)return-59;if(v.tty.ops.ioctl_tcsets){for(var T=Ii(),O=dt[T>>2],V=dt[T+4>>2],J=dt[T+8>>2],st=dt[T+12>>2],ut=[],F=0;F<32;F++)ut.push(ot[T+F+17]);return v.tty.ops.ioctl_tcsets(v.tty,c,{c_iflag:O,c_oflag:V,c_cflag:J,c_lflag:st,c_cc:ut})}return 0}case 21519:{if(!v.tty)return-59;var T=Ii();return dt[T>>2]=0,0}case 21520:return v.tty?-28:-59;case 21531:{var T=Ii();return D.ioctl(v,c,T)}case 21523:{if(!v.tty)return-59;if(v.tty.ops.ioctl_tiocgwinsz){var vt=v.tty.ops.ioctl_tiocgwinsz(v.tty),T=Ii();kt[T>>1]=vt[0],kt[T+2>>1]=vt[1]}return 0}case 21524:return v.tty?0:-59;case 21515:return v.tty?0:-59;default:return-28}}catch(_t){if(typeof D>"u"||_t.name!=="ErrnoError")throw _t;return-_t.errno}}function S0(o,c){try{return o=Se.getStr(o),Se.writeStat(c,D.lstat(o))}catch(m){if(typeof D>"u"||m.name!=="ErrnoError")throw m;return-m.errno}}function M0(o,c,m,v){try{c=Se.getStr(c);var M=v&256,T=v&4096;return v=v&-6401,I(!v,`unknown flags in __syscall_newfstatat: ${v}`),c=Se.calculateAt(o,c,T),Se.writeStat(m,M?D.lstat(c):D.stat(c))}catch(F){if(typeof D>"u"||F.name!=="ErrnoError")throw F;return-F.errno}}function w0(o,c,m,v){Se.varargs=v;try{c=Se.getStr(c),c=Se.calculateAt(o,c);var M=v?qe():0;return D.open(c,m,M).fd}catch(T){if(typeof D>"u"||T.name!=="ErrnoError")throw T;return-T.errno}}function E0(o,c){try{return o=Se.getStr(o),Se.writeStat(c,D.stat(o))}catch(m){if(typeof D>"u"||m.name!=="ErrnoError")throw m;return-m.errno}}var T0=()=>at("native code called abort()"),$e=o=>{for(var c="";;){var m=ft[o++];if(!m)return c;c+=String.fromCharCode(m)}},bs={},Hr={},za={},xo=class extends Error{constructor(c){super(c),this.name="BindingError"}},we=o=>{throw new xo(o)};function A0(o,c,m={}){var v=c.name;if(o||we(`type "${v}" must have a positive integer typeid pointer`),Hr.hasOwnProperty(o)){if(m.ignoreDuplicateRegistrations)return;we(`Cannot register type '${v}' twice`)}if(Hr[o]=c,delete za[o],bs.hasOwnProperty(o)){var M=bs[o];delete bs[o],M.forEach(T=>T())}}function Qn(o,c,m={}){if(c.argPackAdvance===void 0)throw new TypeError("registerType registeredInstance requires argPackAdvance");return A0(o,c,m)}var ud=(o,c,m)=>{switch(c){case 1:return m?v=>ot[v]:v=>ft[v];case 2:return m?v=>kt[v>>1]:v=>Mt[v>>1];case 4:return m?v=>dt[v>>2]:v=>Dt[v>>2];case 8:return m?v=>Xt[v>>3]:v=>Zt[v>>3];default:throw new TypeError(`invalid integer width (${c}): ${o}`)}},Gr=o=>{if(o===null)return"null";var c=typeof o;return c==="object"||c==="array"||c==="function"?o.toString():""+o},fd=(o,c,m,v)=>{if(c<m||c>v)throw new TypeError(`Passing a number "${Gr(c)}" from JS side to C/C++ side to an argument of type "${o}", which is outside the valid range [${m}, ${v}]!`)},C0=(o,c,m,v,M)=>{c=$e(c);let T=v===0n,F=O=>O;if(T){let O=m*8;F=V=>BigInt.asUintN(O,V),M=F(M)}Qn(o,{name:c,fromWireType:F,toWireType:(O,V)=>{if(typeof V=="number")V=BigInt(V);else if(typeof V!="bigint")throw new TypeError(`Cannot convert "${Gr(V)}" to ${this.name}`);return fd(c,V,v,M),V},argPackAdvance:Di,readValueFromPointer:ud(c,m,!T),destructorFunction:null})},Di=8,R0=(o,c,m,v)=>{c=$e(c),Qn(o,{name:c,fromWireType:function(M){return!!M},toWireType:function(M,T){return T?m:v},argPackAdvance:Di,readValueFromPointer:function(M){return this.fromWireType(ft[M])},destructorFunction:null})},P0=o=>({count:o.count,deleteScheduled:o.deleteScheduled,preservePointerOnDelete:o.preservePointerOnDelete,ptr:o.ptr,ptrType:o.ptrType,smartPtr:o.smartPtr,smartPtrType:o.smartPtrType}),kh=o=>{function c(m){return m.$$.ptrType.registeredClass.name}we(c(o)+" instance already deleted")},Bh=!1,dd=o=>{},I0=o=>{o.smartPtr?o.smartPtrType.rawDestructor(o.smartPtr):o.ptrType.registeredClass.rawDestructor(o.ptr)},pd=o=>{o.count.value-=1;var c=o.count.value===0;c&&I0(o)},md=(o,c,m)=>{if(c===m)return o;if(m.baseClass===void 0)return null;var v=md(o,c,m.baseClass);return v===null?null:m.downcast(v)},gd={},D0={},F0=(o,c)=>{for(c===void 0&&we("ptr should not be undefined");o.baseClass;)c=o.upcast(c),o=o.baseClass;return c},L0=(o,c)=>(c=F0(o,c),D0[c]),U0=class extends Error{constructor(c){super(c),this.name="InternalError"}},Va=o=>{throw new U0(o)},Ha=(o,c)=>{(!c.ptrType||!c.ptr)&&Va("makeClassHandle requires ptr and ptrType");var m=!!c.smartPtrType,v=!!c.smartPtr;return m!==v&&Va("Both smartPtrType and smartPtr must be specified"),c.count={value:1},bo(Object.create(o,{$$:{value:c,writable:!0}}))};function _d(o){var c=this.getPointee(o);if(!c)return this.destructor(o),null;var m=L0(this.registeredClass,c);if(m!==void 0){if(m.$$.count.value===0)return m.$$.ptr=c,m.$$.smartPtr=o,m.clone();var v=m.clone();return this.destructor(o),v}function M(){return this.isSmartPointer?Ha(this.registeredClass.instancePrototype,{ptrType:this.pointeeType,ptr:c,smartPtrType:this,smartPtr:o}):Ha(this.registeredClass.instancePrototype,{ptrType:this,ptr:o})}var T=this.registeredClass.getActualType(c),F=gd[T];if(!F)return M.call(this);var O;this.isConst?O=F.constPointerType:O=F.pointerType;var V=md(c,this.registeredClass,O.registeredClass);return V===null?M.call(this):this.isSmartPointer?Ha(O.registeredClass.instancePrototype,{ptrType:O,ptr:V,smartPtrType:this,smartPtr:o}):Ha(O.registeredClass.instancePrototype,{ptrType:O,ptr:V})}var bo=o=>typeof FinalizationRegistry>"u"?(bo=c=>c,o):(Bh=new FinalizationRegistry(c=>{console.warn(c.leakWarning),pd(c.$$)}),bo=c=>{var m=c.$$,v=!!m.smartPtr;if(v){var M={$$:m},T=m.ptrType.registeredClass,F=new Error(`Embind found a leaked C++ instance ${T.name} <${$t(m.ptr)}>.
We'll free it automatically in this case, but this functionality is not reliable across various environments.
Make sure to invoke .delete() manually once you're done with the instance instead.
Originally allocated`);"captureStackTrace"in Error&&Error.captureStackTrace(F,_d),M.leakWarning=F.stack.replace(/^Error: /,""),Bh.register(c,M,c)}return c},dd=c=>Bh.unregister(c),bo(o)),Ga=[],N0=()=>{for(;Ga.length;){var o=Ga.pop();o.$$.deleteScheduled=!1,o.delete()}},vd,O0=()=>{let o=Wa.prototype;Object.assign(o,{isAliasOf(m){if(!(this instanceof Wa)||!(m instanceof Wa))return!1;var v=this.$$.ptrType.registeredClass,M=this.$$.ptr;m.$$=m.$$;for(var T=m.$$.ptrType.registeredClass,F=m.$$.ptr;v.baseClass;)M=v.upcast(M),v=v.baseClass;for(;T.baseClass;)F=T.upcast(F),T=T.baseClass;return v===T&&M===F},clone(){if(this.$$.ptr||kh(this),this.$$.preservePointerOnDelete)return this.$$.count.value+=1,this;var m=bo(Object.create(Object.getPrototypeOf(this),{$$:{value:P0(this.$$)}}));return m.$$.count.value+=1,m.$$.deleteScheduled=!1,m},delete(){this.$$.ptr||kh(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&we("Object already scheduled for deletion"),dd(this),pd(this.$$),this.$$.preservePointerOnDelete||(this.$$.smartPtr=void 0,this.$$.ptr=void 0)},isDeleted(){return!this.$$.ptr},deleteLater(){return this.$$.ptr||kh(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&we("Object already scheduled for deletion"),Ga.push(this),Ga.length===1&&vd&&vd(N0),this.$$.deleteScheduled=!0,this}});let c=Symbol.dispose;c&&(o[c]=o.delete)};function Wa(){}var Xa=(o,c)=>Object.defineProperty(c,"name",{value:o}),zh=(o,c,m)=>{if(o[c].overloadTable===void 0){var v=o[c];o[c]=function(...M){return o[c].overloadTable.hasOwnProperty(M.length)||we(`Function '${m}' called with an invalid number of arguments (${M.length}) - expects one of (${o[c].overloadTable})!`),o[c].overloadTable[M.length].apply(this,M)},o[c].overloadTable=[],o[c].overloadTable[v.argCount]=v}},Vh=(o,c,m)=>{e.hasOwnProperty(o)?((m===void 0||e[o].overloadTable!==void 0&&e[o].overloadTable[m]!==void 0)&&we(`Cannot register public name '${o}' twice`),zh(e,o,o),e[o].overloadTable.hasOwnProperty(m)&&we(`Cannot register multiple overloads of a function with the same number of arguments (${m})!`),e[o].overloadTable[m]=c):(e[o]=c,e[o].argCount=m)},k0=48,B0=57,z0=o=>{I(typeof o=="string"),o=o.replace(/[^a-zA-Z0-9_]/g,"$");var c=o.charCodeAt(0);return c>=k0&&c<=B0?`_${o}`:o};function V0(o,c,m,v,M,T,F,O){this.name=o,this.constructor=c,this.instancePrototype=m,this.rawDestructor=v,this.baseClass=M,this.getActualType=T,this.upcast=F,this.downcast=O,this.pureVirtualFunctions=[]}var qa=(o,c,m)=>{for(;c!==m;)c.upcast||we(`Expected null or instance of ${m.name}, got an instance of ${c.name}`),o=c.upcast(o),c=c.baseClass;return o};function H0(o,c){if(c===null)return this.isReference&&we(`null is not a valid ${this.name}`),0;c.$$||we(`Cannot pass "${Gr(c)}" as a ${this.name}`),c.$$.ptr||we(`Cannot pass deleted object as a pointer of type ${this.name}`);var m=c.$$.ptrType.registeredClass,v=qa(c.$$.ptr,m,this.registeredClass);return v}function G0(o,c){var m;if(c===null)return this.isReference&&we(`null is not a valid ${this.name}`),this.isSmartPointer?(m=this.rawConstructor(),o!==null&&o.push(this.rawDestructor,m),m):0;(!c||!c.$$)&&we(`Cannot pass "${Gr(c)}" as a ${this.name}`),c.$$.ptr||we(`Cannot pass deleted object as a pointer of type ${this.name}`),!this.isConst&&c.$$.ptrType.isConst&&we(`Cannot convert argument of type ${c.$$.smartPtrType?c.$$.smartPtrType.name:c.$$.ptrType.name} to parameter type ${this.name}`);var v=c.$$.ptrType.registeredClass;if(m=qa(c.$$.ptr,v,this.registeredClass),this.isSmartPointer)switch(c.$$.smartPtr===void 0&&we("Passing raw pointer to smart pointer is illegal"),this.sharingPolicy){case 0:c.$$.smartPtrType===this?m=c.$$.smartPtr:we(`Cannot convert argument of type ${c.$$.smartPtrType?c.$$.smartPtrType.name:c.$$.ptrType.name} to parameter type ${this.name}`);break;case 1:m=c.$$.smartPtr;break;case 2:if(c.$$.smartPtrType===this)m=c.$$.smartPtr;else{var M=c.clone();m=this.rawShare(m,Ge.toHandle(()=>M.delete())),o!==null&&o.push(this.rawDestructor,m)}break;default:we("Unsupporting sharing policy")}return m}function W0(o,c){if(c===null)return this.isReference&&we(`null is not a valid ${this.name}`),0;c.$$||we(`Cannot pass "${Gr(c)}" as a ${this.name}`),c.$$.ptr||we(`Cannot pass deleted object as a pointer of type ${this.name}`),c.$$.ptrType.isConst&&we(`Cannot convert argument of type ${c.$$.ptrType.name} to parameter type ${this.name}`);var m=c.$$.ptrType.registeredClass,v=qa(c.$$.ptr,m,this.registeredClass);return v}function $a(o){return this.fromWireType(Dt[o>>2])}var X0=()=>{Object.assign(Ya.prototype,{getPointee(o){return this.rawGetPointee&&(o=this.rawGetPointee(o)),o},destructor(o){this.rawDestructor?.(o)},argPackAdvance:Di,readValueFromPointer:$a,fromWireType:_d})};function Ya(o,c,m,v,M,T,F,O,V,J,st){this.name=o,this.registeredClass=c,this.isReference=m,this.isConst=v,this.isSmartPointer=M,this.pointeeType=T,this.sharingPolicy=F,this.rawGetPointee=O,this.rawConstructor=V,this.rawShare=J,this.rawDestructor=st,!M&&c.baseClass===void 0?v?(this.toWireType=H0,this.destructorFunction=null):(this.toWireType=W0,this.destructorFunction=null):this.toWireType=G0}var yd=(o,c,m)=>{e.hasOwnProperty(o)||Va("Replacing nonexistent public symbol"),e[o].overloadTable!==void 0&&m!==void 0?e[o].overloadTable[m]=c:(e[o]=c,e[o].argCount=m)},xd=[],ja,Tt=o=>{var c=xd[o];return c||(xd[o]=c=ja.get(o)),I(ja.get(o)==c,"JavaScript-side Wasm function table mirror is out of date!"),c},Fi=(o,c,m=!1)=>{I(!m,"Async bindings are only supported with JSPI."),o=$e(o);function v(){var T=Tt(c);return T}var M=v();return typeof M!="function"&&we(`unknown function pointer with signature ${o}: ${c}`),M};class q0 extends Error{}var bd=o=>{var c=Bd(o),m=$e(c);return hi(c),m},Wr=(o,c)=>{var m=[],v={};function M(T){if(!v[T]&&!Hr[T]){if(za[T]){za[T].forEach(M);return}m.push(T),v[T]=!0}}throw c.forEach(M),new q0(`${o}: `+m.map(bd).join([", "]))},li=(o,c,m)=>{o.forEach(O=>za[O]=c);function v(O){var V=m(O);V.length!==o.length&&Va("Mismatched type converter count");for(var J=0;J<o.length;++J)Qn(o[J],V[J])}var M=new Array(c.length),T=[],F=0;c.forEach((O,V)=>{Hr.hasOwnProperty(O)?M[V]=Hr[O]:(T.push(O),bs.hasOwnProperty(O)||(bs[O]=[]),bs[O].push(()=>{M[V]=Hr[O],++F,F===T.length&&v(M)}))}),T.length===0&&v(M)},$0=(o,c,m,v,M,T,F,O,V,J,st,ut,vt)=>{st=$e(st),T=Fi(M,T),O&&=Fi(F,O),J&&=Fi(V,J),vt=Fi(ut,vt);var _t=z0(st);Vh(_t,function(){Wr(`Cannot construct ${st} due to unbound types`,[v])}),li([o,c,m],v?[v]:[],St=>{St=St[0];var se,Me;v?(se=St.registeredClass,Me=se.instancePrototype):Me=Wa.prototype;var be=Xa(st,function(...Be){if(Object.getPrototypeOf(this)!==Ve)throw new xo(`Use 'new' to construct ${st}`);if(Re.constructor_body===void 0)throw new xo(`${st} has no accessible constructor`);var wo=Re.constructor_body[Be.length];if(wo===void 0)throw new xo(`Tried to invoke ctor of ${st} with invalid number of parameters (${Be.length}) - expected (${Object.keys(Re.constructor_body).toString()}) parameters instead!`);return wo.apply(this,Be)}),Ve=Object.create(Me,{constructor:{value:be}});be.prototype=Ve;var Re=new V0(st,be,Ve,vt,se,T,O,J);Re.baseClass&&(Re.baseClass.__derivedClasses??=[],Re.baseClass.__derivedClasses.push(Re));var In=new Ya(st,Re,!0,!1,!1),an=new Ya(st+"*",Re,!1,!1,!1),kn=new Ya(st+" const*",Re,!1,!0,!1);return gd[o]={pointerType:an,constPointerType:kn},yd(_t,be),[In,an,kn]})},Hh=o=>{for(;o.length;){var c=o.pop(),m=o.pop();m(c)}};function Sd(o){for(var c=1;c<o.length;++c)if(o[c]!==null&&o[c].destructorFunction===void 0)return!0;return!1}function Y0(o,c,m,v,M){if(o<c||o>m){var T=c==m?c:`${c} to ${m}`;M(`function ${v} called with ${o} arguments, expected ${T}`)}}function j0(o,c,m,v){var M=Sd(o),T=o.length-2,F=[],O=["fn"];c&&O.push("thisWired");for(var V=0;V<T;++V)F.push(`arg${V}`),O.push(`arg${V}Wired`);F=F.join(","),O=O.join(",");var J=`return function (${F}) {
`;J+=`checkArgCount(arguments.length, minArgs, maxArgs, humanName, throwBindingError);
`,M&&(J+=`var destructors = [];
`);var st=M?"destructors":"null",ut=["humanName","throwBindingError","invoker","fn","runDestructors","retType","classParam"];c&&(J+=`var thisWired = classParam['toWireType'](${st}, this);
`);for(var V=0;V<T;++V)J+=`var arg${V}Wired = argType${V}['toWireType'](${st}, arg${V});
`,ut.push(`argType${V}`);if(J+=(m||v?"var rv = ":"")+`invoker(${O});
`,M)J+=`runDestructors(destructors);
`;else for(var V=c?1:2;V<o.length;++V){var vt=V===1?"thisWired":"arg"+(V-2)+"Wired";o[V].destructorFunction!==null&&(J+=`${vt}_dtor(${vt});
`,ut.push(`${vt}_dtor`))}return m&&(J+=`var ret = retType['fromWireType'](rv);
return ret;
`),J+=`}
`,ut.push("checkArgCount","minArgs","maxArgs"),J=`if (arguments.length !== ${ut.length}){ throw new Error(humanName + "Expected ${ut.length} closure arguments " + arguments.length + " given."); }
${J}`,[ut,J]}function Z0(o){for(var c=o.length-2,m=o.length-1;m>=2&&o[m].optional;--m)c--;return c}function Za(o,c,m,v,M,T){var F=c.length;F<2&&we("argTypes array size mismatch! Must at least get return value and 'this' types!"),I(!T,"Async bindings are only supported with JSPI.");for(var O=c[1]!==null&&m!==null,V=Sd(c),J=c[0].name!=="void",st=F-2,ut=Z0(c),vt=[o,we,v,M,Hh,c[0],c[1]],_t=0;_t<F-2;++_t)vt.push(c[_t+2]);if(!V)for(var _t=O?1:2;_t<c.length;++_t)c[_t].destructorFunction!==null&&vt.push(c[_t].destructorFunction);vt.push(Y0,ut,st);let[St,se]=j0(c,O,J,T);var Me=new Function(...St,se)(...vt);return Xa(o,Me)}var Ja=(o,c)=>{for(var m=[],v=0;v<o;v++)m.push(Dt[c+v*4>>2]);return m},Gh=o=>{o=o.trim();let c=o.indexOf("(");return c===-1?o:(I(o.endsWith(")"),"Parentheses for argument names should match."),o.slice(0,c))},J0=(o,c,m,v,M,T,F,O,V)=>{var J=Ja(m,v);c=$e(c),c=Gh(c),T=Fi(M,T,O),li([],[o],st=>{st=st[0];var ut=`${st.name}.${c}`;function vt(){Wr(`Cannot call ${ut} due to unbound types`,J)}c.startsWith("@@")&&(c=Symbol[c.substring(2)]);var _t=st.registeredClass.constructor;return _t[c]===void 0?(vt.argCount=m-1,_t[c]=vt):(zh(_t,c,ut),_t[c].overloadTable[m-1]=vt),li([],J,St=>{var se=[St[0],null].concat(St.slice(1)),Me=Za(ut,se,null,T,F,O);if(_t[c].overloadTable===void 0?(Me.argCount=m-1,_t[c]=Me):_t[c].overloadTable[m-1]=Me,st.registeredClass.__derivedClasses)for(let be of st.registeredClass.__derivedClasses)be.constructor.hasOwnProperty(c)||(be.constructor[c]=Me);return[]}),[]})},K0=(o,c,m,v,M,T)=>{I(c>0);var F=Ja(c,m);M=Fi(v,M),li([],[o],O=>{O=O[0];var V=`constructor ${O.name}`;if(O.registeredClass.constructor_body===void 0&&(O.registeredClass.constructor_body=[]),O.registeredClass.constructor_body[c-1]!==void 0)throw new xo(`Cannot register multiple constructors with identical number of parameters (${c-1}) for class '${O.name}'! Overload resolution is currently only performed using the parameter count, not actual type info!`);return O.registeredClass.constructor_body[c-1]=()=>{Wr(`Cannot construct ${O.name} due to unbound types`,F)},li([],F,J=>(J.splice(1,0,null),O.registeredClass.constructor_body[c-1]=Za(V,J,null,M,T),[])),[]})},Q0=(o,c,m,v,M,T,F,O,V,J)=>{var st=Ja(m,v);c=$e(c),c=Gh(c),T=Fi(M,T,V),li([],[o],ut=>{ut=ut[0];var vt=`${ut.name}.${c}`;c.startsWith("@@")&&(c=Symbol[c.substring(2)]),O&&ut.registeredClass.pureVirtualFunctions.push(c);function _t(){Wr(`Cannot call ${vt} due to unbound types`,st)}var St=ut.registeredClass.instancePrototype,se=St[c];return se===void 0||se.overloadTable===void 0&&se.className!==ut.name&&se.argCount===m-2?(_t.argCount=m-2,_t.className=ut.name,St[c]=_t):(zh(St,c,vt),St[c].overloadTable[m-2]=_t),li([],st,Me=>{var be=Za(vt,Me,ut,T,F,V);return St[c].overloadTable===void 0?(be.argCount=m-2,St[c]=be):St[c].overloadTable[m-2]=be,[]}),[]})},Md=(o,c,m)=>(o instanceof Object||we(`${m} with invalid "this": ${o}`),o instanceof c.registeredClass.constructor||we(`${m} incompatible with "this" of type ${o.constructor.name}`),o.$$.ptr||we(`cannot call emscripten binding method ${m} on deleted object`),qa(o.$$.ptr,o.$$.ptrType.registeredClass,c.registeredClass)),t_=(o,c,m,v,M,T,F,O,V,J)=>{c=$e(c),M=Fi(v,M),li([],[o],st=>{st=st[0];var ut=`${st.name}.${c}`,vt={get(){Wr(`Cannot access ${ut} due to unbound types`,[m,F])},enumerable:!0,configurable:!0};return V?vt.set=()=>Wr(`Cannot access ${ut} due to unbound types`,[m,F]):vt.set=_t=>we(ut+" is a read-only property"),Object.defineProperty(st.registeredClass.instancePrototype,c,vt),li([],V?[m,F]:[m],_t=>{var St=_t[0],se={get(){var be=Md(this,st,ut+" getter");return St.fromWireType(M(T,be))},enumerable:!0};if(V){V=Fi(O,V);var Me=_t[1];se.set=function(be){var Ve=Md(this,st,ut+" setter"),Re=[];V(J,Ve,Me.toWireType(Re,be)),Hh(Re)}}return Object.defineProperty(st.registeredClass.instancePrototype,c,se),[]}),[]})},e_=(o,c,m)=>{o=$e(o),li([],[c],v=>(v=v[0],e[o]=v.fromWireType(m),[]))},wd=[],Li=[0,1,,1,null,1,!0,1,!1,1],Wh=o=>{o>9&&--Li[o+1]===0&&(I(Li[o]!==void 0,"Decref for unallocated handle."),Li[o]=void 0,wd.push(o))},Ge={toValue:o=>(o||we(`Cannot use deleted val. handle = ${o}`),I(o===2||Li[o]!==void 0&&o%2===0,`invalid handle: ${o}`),Li[o]),toHandle:o=>{switch(o){case void 0:return 2;case null:return 4;case!0:return 6;case!1:return 8;default:{let c=wd.pop()||Li.length;return Li[c]=o,Li[c+1]=1,c}}}},Ed={name:"emscripten::val",fromWireType:o=>{var c=Ge.toValue(o);return Wh(o),c},toWireType:(o,c)=>Ge.toHandle(c),argPackAdvance:Di,readValueFromPointer:$a,destructorFunction:null},Td=o=>Qn(o,Ed),n_=(o,c,m)=>{switch(c){case 1:return m?function(v){return this.fromWireType(ot[v])}:function(v){return this.fromWireType(ft[v])};case 2:return m?function(v){return this.fromWireType(kt[v>>1])}:function(v){return this.fromWireType(Mt[v>>1])};case 4:return m?function(v){return this.fromWireType(dt[v>>2])}:function(v){return this.fromWireType(Dt[v>>2])};default:throw new TypeError(`invalid integer width (${c}): ${o}`)}},i_=(o,c,m,v)=>{c=$e(c);function M(){}M.values={},Qn(o,{name:c,constructor:M,fromWireType:function(T){return this.constructor.values[T]},toWireType:(T,F)=>F.value,argPackAdvance:Di,readValueFromPointer:n_(c,m,v),destructorFunction:null}),Vh(c,M)},So=(o,c)=>{var m=Hr[o];return m===void 0&&we(`${c} has unknown type ${bd(o)}`),m},r_=(o,c,m)=>{var v=So(o,"enum");c=$e(c);var M=v.constructor,T=Object.create(v.constructor.prototype,{value:{value:m},constructor:{value:Xa(`${v.name}_${c}`,function(){})}});M.values[m]=T,M[c]=T},s_=(o,c)=>{switch(c){case 4:return function(m){return this.fromWireType(H[m>>2])};case 8:return function(m){return this.fromWireType(ae[m>>3])};default:throw new TypeError(`invalid float width (${c}): ${o}`)}},o_=(o,c,m)=>{c=$e(c),Qn(o,{name:c,fromWireType:v=>v,toWireType:(v,M)=>{if(typeof M!="number"&&typeof M!="boolean")throw new TypeError(`Cannot convert ${Gr(M)} to ${this.name}`);return M},argPackAdvance:Di,readValueFromPointer:s_(c,m),destructorFunction:null})},a_=(o,c,m,v,M,T,F,O)=>{var V=Ja(c,m);o=$e(o),o=Gh(o),M=Fi(v,M,F),Vh(o,function(){Wr(`Cannot call ${o} due to unbound types`,V)},c-1),li([],V,J=>{var st=[J[0],null].concat(J.slice(1));return yd(o,Za(o,st,null,M,T,F),c-1),[]})},c_=(o,c,m,v,M)=>{c=$e(c);let T=v===0,F=V=>V;if(T){var O=32-8*m;F=V=>V<<O>>>O,M=F(M)}Qn(o,{name:c,fromWireType:F,toWireType:(V,J)=>{if(typeof J!="number"&&typeof J!="boolean")throw new TypeError(`Cannot convert "${Gr(J)}" to ${c}`);return fd(c,J,v,M),J},argPackAdvance:Di,readValueFromPointer:ud(c,m,v!==0),destructorFunction:null})},l_=(o,c,m)=>{var v=[Int8Array,Uint8Array,Int16Array,Uint16Array,Int32Array,Uint32Array,Float32Array,Float64Array,BigInt64Array,BigUint64Array],M=v[c];function T(F){var O=Dt[F>>2],V=Dt[F+4>>2];return new M(ot.buffer,V,O)}m=$e(m),Qn(o,{name:m,fromWireType:T,argPackAdvance:Di,readValueFromPointer:T},{ignoreDuplicateRegistrations:!0})},h_=Object.assign({optional:!0},Ed),u_=(o,c)=>{Qn(o,h_)},Xr=(o,c,m)=>(I(typeof m=="number","stringToUTF8(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),le(o,ft,c,m)),f_=(o,c)=>{c=$e(c);var m=!0;Qn(o,{name:c,fromWireType(v){var M=Dt[v>>2],T=v+4,F;if(m)for(var O=T,V=0;V<=M;++V){var J=T+V;if(V==M||ft[J]==0){var st=J-O,ut=Jn(O,st);F===void 0?F=ut:(F+="\0",F+=ut),O=J+1}}else{for(var vt=new Array(M),V=0;V<M;++V)vt[V]=String.fromCharCode(ft[T+V]);F=vt.join("")}return hi(v),F},toWireType(v,M){M instanceof ArrayBuffer&&(M=new Uint8Array(M));var T,F=typeof M=="string";F||ArrayBuffer.isView(M)&&M.BYTES_PER_ELEMENT==1||we("Cannot pass non-string to std::string"),m&&F?T=Wt(M):T=M.length;var O=Yh(4+T+1),V=O+4;if(Dt[O>>2]=T,F)if(m)Xr(M,V,T+1);else for(var J=0;J<T;++J){var st=M.charCodeAt(J);st>255&&(hi(O),we("String has UTF-16 code units that do not fit in 8 bits")),ft[V+J]=st}else ft.set(M,V);return v!==null&&v.push(hi,O),O},argPackAdvance:Di,readValueFromPointer:$a,destructorFunction(v){hi(v)}})},Ad=typeof TextDecoder<"u"?new TextDecoder("utf-16le"):void 0,d_=(o,c)=>{I(o%2==0,"Pointer passed to UTF16ToString must be aligned to two bytes!");for(var m=o>>1,v=m+c/2,M=m;!(M>=v)&&Mt[M];)++M;if(M-m>16&&Ad)return Ad.decode(Mt.subarray(m,M));for(var T="",F=m;!(F>=v);++F){var O=Mt[F];if(O==0)break;T+=String.fromCharCode(O)}return T},p_=(o,c,m)=>{if(I(c%2==0,"Pointer passed to stringToUTF16 must be aligned to two bytes!"),I(typeof m=="number","stringToUTF16(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),m??=2147483647,m<2)return 0;m-=2;for(var v=c,M=m<o.length*2?m/2:o.length,T=0;T<M;++T){var F=o.charCodeAt(T);kt[c>>1]=F,c+=2}return kt[c>>1]=0,c-v},m_=o=>o.length*2,g_=(o,c)=>{I(o%4==0,"Pointer passed to UTF32ToString must be aligned to four bytes!");for(var m="",v=0;!(v>=c/4);v++){var M=dt[o+v*4>>2];if(!M)break;m+=String.fromCodePoint(M)}return m},__=(o,c,m)=>{if(I(c%4==0,"Pointer passed to stringToUTF32 must be aligned to four bytes!"),I(typeof m=="number","stringToUTF32(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),m??=2147483647,m<4)return 0;for(var v=c,M=v+m-4,T=0;T<o.length;++T){var F=o.codePointAt(T);if(F>65535&&T++,dt[c>>2]=F,c+=4,c+4>M)break}return dt[c>>2]=0,c-v},v_=o=>{for(var c=0,m=0;m<o.length;++m){var v=o.codePointAt(m);v>65535&&m++,c+=4}return c},y_=(o,c,m)=>{m=$e(m);var v,M,T,F;c===2?(v=d_,M=p_,F=m_,T=O=>Mt[O>>1]):c===4&&(v=g_,M=__,F=v_,T=O=>Dt[O>>2]),Qn(o,{name:m,fromWireType:O=>{for(var V=Dt[O>>2],J,st=O+4,ut=0;ut<=V;++ut){var vt=O+4+ut*c;if(ut==V||T(vt)==0){var _t=vt-st,St=v(st,_t);J===void 0?J=St:(J+="\0",J+=St),st=vt+c}}return hi(O),J},toWireType:(O,V)=>{typeof V!="string"&&we(`Cannot pass non-string to C++ string type ${m}`);var J=F(V),st=Yh(4+J+c);return Dt[st>>2]=J/c,M(V,st+4,J+c),O!==null&&O.push(hi,st),st},argPackAdvance:Di,readValueFromPointer:$a,destructorFunction(O){hi(O)}})},x_=(o,c)=>{Td(o)},b_=(o,c)=>{c=$e(c),Qn(o,{isVoid:!0,name:c,argPackAdvance:0,fromWireType:()=>{},toWireType:(m,v)=>{}})},S_=()=>{throw new G},Cd=(o,c,m)=>{var v=[],M=o.toWireType(v,m);return v.length&&(Dt[c>>2]=Ge.toHandle(v)),M},M_=(o,c,m)=>(o=Ge.toValue(o),c=So(c,"emval::as"),Cd(c,m,o)),w_=(o,c)=>(o=Ge.toValue(o),c=So(c,"emval::as"),c.toWireType(null,o)),Ka=[],E_=(o,c,m,v)=>(o=Ka[o],c=Ge.toValue(c),o(null,c,m,v)),T_={},Xh=o=>{var c=T_[o];return c===void 0?$e(o):c},A_=(o,c,m,v,M)=>(o=Ka[o],c=Ge.toValue(c),m=Xh(m),o(c,c[m],v,M)),Rd=()=>globalThis,C_=o=>o===0?Ge.toHandle(Rd()):(o=Xh(o),Ge.toHandle(Rd()[o])),R_=o=>{var c=Ka.length;return Ka.push(o),c},P_=(o,c)=>{for(var m=new Array(o),v=0;v<o;++v)m[v]=So(Dt[c+v*4>>2],`parameter ${v}`);return m},I_=(o,c,m)=>{var v=P_(o,c),M=v.shift();o--;var T=`return function (obj, func, destructorsRef, args) {
`,F=0,O=[];m===0&&O.push("obj");for(var V=["retType"],J=[M],st=0;st<o;++st)O.push(`arg${st}`),V.push(`argType${st}`),J.push(v[st]),T+=`  var arg${st} = argType${st}.readValueFromPointer(args${F?"+"+F:""});
`,F+=v[st].argPackAdvance;var ut=m===1?"new func":"func.call";T+=`  var rv = ${ut}(${O.join(", ")});
`,M.isVoid||(V.push("emval_returnValue"),J.push(Cd),T+=`  return emval_returnValue(retType, destructorsRef, rv);
`),T+=`};
`;var vt=new Function(...V,T)(...J),_t=`methodCaller<(${v.map(St=>St.name).join(", ")}) => ${M.name}>`;return R_(Xa(_t,vt))},D_=(o,c)=>(o=Ge.toValue(o),c=Ge.toValue(c),Ge.toHandle(o[c])),F_=o=>{o>9&&(Li[o+1]+=1)},L_=o=>(o=Ge.toValue(o),typeof o=="number"),U_=o=>(o=Ge.toValue(o),typeof o=="string"),N_=()=>Ge.toHandle([]),O_=o=>Ge.toHandle(Xh(o)),k_=o=>{var c=Ge.toValue(o);Hh(c),Wh(o)},B_=(o,c)=>{o=So(o,"_emval_take_value");var m=o.readValueFromPointer(c);return Ge.toHandle(m)},z_=o=>{throw o=Ge.toValue(o),o},V_=o=>o%4===0&&(o%100!==0||o%400===0),H_=[0,31,60,91,121,152,182,213,244,274,305,335],G_=[0,31,59,90,120,151,181,212,243,273,304,334],Pd=o=>{var c=V_(o.getFullYear()),m=c?H_:G_,v=m[o.getMonth()]+o.getDate()-1;return v},W_=9007199254740992,X_=-9007199254740992,qh=o=>o<X_||o>W_?NaN:Number(o);function q_(o,c){o=qh(o);var m=new Date(o*1e3);dt[c>>2]=m.getSeconds(),dt[c+4>>2]=m.getMinutes(),dt[c+8>>2]=m.getHours(),dt[c+12>>2]=m.getDate(),dt[c+16>>2]=m.getMonth(),dt[c+20>>2]=m.getFullYear()-1900,dt[c+24>>2]=m.getDay();var v=Pd(m)|0;dt[c+28>>2]=v,dt[c+36>>2]=-(m.getTimezoneOffset()*60);var M=new Date(m.getFullYear(),0,1),T=new Date(m.getFullYear(),6,1).getTimezoneOffset(),F=M.getTimezoneOffset(),O=(T!=F&&m.getTimezoneOffset()==Math.min(F,T))|0;dt[c+32>>2]=O}var $_=function(o){var c=(()=>{var m=new Date(dt[o+20>>2]+1900,dt[o+16>>2],dt[o+12>>2],dt[o+8>>2],dt[o+4>>2],dt[o>>2],0),v=dt[o+32>>2],M=m.getTimezoneOffset(),T=new Date(m.getFullYear(),0,1),F=new Date(m.getFullYear(),6,1).getTimezoneOffset(),O=T.getTimezoneOffset(),V=Math.min(O,F);if(v<0)dt[o+32>>2]=+(F!=O&&V==M);else if(v>0!=(V==M)){var J=Math.max(O,F),st=v>0?V:J;m.setTime(m.getTime()+(st-M)*6e4)}dt[o+24>>2]=m.getDay();var ut=Pd(m)|0;dt[o+28>>2]=ut,dt[o>>2]=m.getSeconds(),dt[o+4>>2]=m.getMinutes(),dt[o+8>>2]=m.getHours(),dt[o+12>>2]=m.getDate(),dt[o+16>>2]=m.getMonth(),dt[o+20>>2]=m.getYear();var vt=m.getTime();return isNaN(vt)?-1:vt/1e3})();return BigInt(c)},Y_=(o,c,m,v)=>{var M=new Date().getFullYear(),T=new Date(M,0,1),F=new Date(M,6,1),O=T.getTimezoneOffset(),V=F.getTimezoneOffset(),J=Math.max(O,V);Dt[o>>2]=J*60,dt[c>>2]=+(O!=V);var st=_t=>{var St=_t>=0?"-":"+",se=Math.abs(_t),Me=String(Math.floor(se/60)).padStart(2,"0"),be=String(se%60).padStart(2,"0");return`UTC${St}${Me}${be}`},ut=st(O),vt=st(V);I(ut),I(vt),I(Wt(ut)<=16,`timezone name truncated to fit in TZNAME_MAX (${ut})`),I(Wt(vt)<=16,`timezone name truncated to fit in TZNAME_MAX (${vt})`),V<O?(Xr(ut,m,17),Xr(vt,v,17)):(Xr(ut,v,17),Xr(vt,m,17))},Id=()=>performance.now(),Dd=()=>Date.now(),j_=1,Z_=o=>o>=0&&o<=3;function J_(o,c,m){if(c=qh(c),!Z_(o))return 28;var v;if(o===0)v=Dd();else if(j_)v=Id();else return 52;var M=Math.round(v*1e3*1e3);return Xt[m>>3]=BigInt(M),0}var Qa=[],K_=(o,c)=>{I(Array.isArray(Qa)),I(c%16==0),Qa.length=0;for(var m;m=ft[o++];){var v=String.fromCharCode(m),M=["d","f","i","p"];M.push("j"),I(M.includes(v),`Invalid character ${m}("${v}") in readEmAsmArgs! Use only [${M}], and do not specify "v" for void return argument.`);var T=m!=105;T&=m!=112,c+=T&&c%8?4:0,Qa.push(m==112?Dt[c>>2]:m==106?Xt[c>>3]:m==105?dt[c>>2]:ae[c>>3]),c+=T?8:4}return Qa},Q_=(o,c,m)=>{var v=K_(c,m);return I(kd.hasOwnProperty(o),`No EM_ASM constant found at address ${o}.  The loaded WebAssembly file is likely out of sync with the generated JavaScript.`),kd[o](...v)},tv=(o,c,m)=>Q_(o,c,m),Fd=()=>2147483648,ev=()=>Fd(),nv=(o,c)=>(I(c,"alignment argument is required"),Math.ceil(o/c)*c),iv=o=>{var c=it.buffer,m=(o-c.byteLength+65535)/65536|0;try{return it.grow(m),fe(),1}catch(v){S(`growMemory: Attempted to grow heap from ${c.byteLength} bytes to ${o} bytes, but got error: ${v}`)}},rv=o=>{var c=ft.length;o>>>=0,I(o>c);var m=Fd();if(o>m)return S(`Cannot enlarge memory, requested ${o} bytes, but the limit is ${m} bytes!`),!1;for(var v=1;v<=4;v*=2){var M=c*(1+.2/v);M=Math.min(M,o+100663296);var T=Math.min(m,nv(Math.max(o,M),65536)),F=iv(T);if(F)return!0}return S(`Failed to grow the heap from ${c} bytes to ${T} bytes, not enough memory!`),!1},$h={},sv=()=>h||"./this.program",Mo=()=>{if(!Mo.strings){var o=(typeof navigator=="object"&&navigator.language||"C").replace("-","_")+".UTF-8",c={USER:"web_user",LOGNAME:"web_user",PATH:"/",PWD:"/",HOME:"/home/web_user",LANG:o,_:sv()};for(var m in $h)$h[m]===void 0?delete c[m]:c[m]=$h[m];var v=[];for(var m in c)v.push(`${m}=${c[m]}`);Mo.strings=v}return Mo.strings},ov=(o,c)=>{var m=0,v=0;for(var M of Mo()){var T=c+m;Dt[o+v>>2]=T,m+=Xr(M,T,1/0)+1,v+=4}return 0},av=(o,c)=>{var m=Mo();Dt[o>>2]=m.length;var v=0;for(var M of m)v+=Wt(M)+1;return Dt[c>>2]=v,0},Ld=0,Ud=()=>xt||Ld>0,cv=o=>{L=o,Ud()||(e.onExit?.(o),C=!0),d(o,new ge(o))},lv=(o,c)=>{if(L=o,Tx(),Ud()&&!c){var m=`program exited (with status: ${o}), but keepRuntimeAlive() is set (counter=${Ld}) due to an async operation, so halting execution but not exiting the runtime or preventing further async execution (you can use emscripten_force_exit, if you want to force a true shutdown)`;Ot?.(m),S(m)}cv(o)},hv=lv;function uv(o){try{var c=Se.getStreamFromFD(o);return D.close(c),0}catch(m){if(typeof D>"u"||m.name!=="ErrnoError")throw m;return m.errno}}var fv=(o,c,m,v)=>{for(var M=0,T=0;T<m;T++){var F=Dt[c>>2],O=Dt[c+4>>2];c+=8;var V=D.read(o,ot,F,O,v);if(V<0)return-1;if(M+=V,V<O)break;typeof v<"u"&&(v+=V)}return M};function dv(o,c,m,v){try{var M=Se.getStreamFromFD(o),T=fv(M,c,m);return Dt[v>>2]=T,0}catch(F){if(typeof D>"u"||F.name!=="ErrnoError")throw F;return F.errno}}function pv(o,c,m,v){c=qh(c);try{if(isNaN(c))return 61;var M=Se.getStreamFromFD(o);return D.llseek(M,c,m),Xt[v>>3]=BigInt(M.position),M.getdents&&c===0&&m===0&&(M.getdents=null),0}catch(T){if(typeof D>"u"||T.name!=="ErrnoError")throw T;return T.errno}}var mv=(o,c,m,v)=>{for(var M=0,T=0;T<m;T++){var F=Dt[c>>2],O=Dt[c+4>>2];c+=8;var V=D.write(o,ot,F,O,v);if(V<0)return-1;if(M+=V,V<O)break;typeof v<"u"&&(v+=V)}return M};function gv(o,c,m,v){try{var M=Se.getStreamFromFD(o),T=mv(M,c,m);return Dt[v>>2]=T,0}catch(F){if(typeof D>"u"||F.name!=="ErrnoError")throw F;return F.errno}}var _v=o=>o,vv=o=>{var c=e["_"+o];return I(c,"Cannot call unknown function "+o+", make sure it is exported"),c},yv=(o,c)=>{I(o.length>=0,"writeArrayToMemory array must have a length (should be an array or typed array)"),ot.set(o,c)},tc=o=>Wd(o),xv=o=>{var c=Wt(o)+1,m=tc(c);return Xr(o,m,c),m},Nd=(o,c,m,v,M)=>{var T={string:St=>{var se=0;return St!=null&&St!==0&&(se=xv(St)),se},array:St=>{var se=tc(St.length);return yv(St,se),se}};function F(St){return c==="string"?Jn(St):c==="boolean"?!!St:St}var O=vv(o),V=[],J=0;if(I(c!=="array",'Return type should not be "array".'),v)for(var st=0;st<v.length;st++){var ut=T[m[st]];ut?(J===0&&(J=gt()),V[st]=ut(v[st])):V[st]=v[st]}var vt=O(...V);function _t(St){return J!==0&&ct(J),F(St)}return vt=_t(vt),vt},bv=(o,c,m,v)=>(...M)=>Nd(o,c,m,M,v),Sv=(...o)=>D.createPath(...o),Mv=(...o)=>D.unlink(...o),wv=(...o)=>D.createLazyFile(...o),Ev=(...o)=>D.createDevice(...o),Tv=o=>ec(o),Av=o=>Jh(o),Cv=o=>{var c=gt(),m=tc(4),v=tc(4);qd(o,m,v);var M=Dt[m>>2],T=Dt[v>>2],F=Jn(M);hi(M);var O;return T&&(O=Jn(T),hi(T)),ct(c),[F,O]},Od=o=>Cv(o);D.createPreloadedFile=dn,D.staticInit(),O0(),X0(),I(Li.length===10),e.noExitRuntime&&(xt=e.noExitRuntime),e.preloadPlugins&&(Oe=e.preloadPlugins),e.print&&(E=e.print),e.printErr&&(S=e.printErr),e.wasmBinary&&(A=e.wasmBinary),Iv(),e.arguments&&(u=e.arguments),e.thisProgram&&(h=e.thisProgram),I(typeof e.memoryInitializerPrefixURL>"u","Module.memoryInitializerPrefixURL option was removed, use Module.locateFile instead"),I(typeof e.pthreadMainPrefixURL>"u","Module.pthreadMainPrefixURL option was removed, use Module.locateFile instead"),I(typeof e.cdInitializerPrefixURL>"u","Module.cdInitializerPrefixURL option was removed, use Module.locateFile instead"),I(typeof e.filePackagePrefixURL>"u","Module.filePackagePrefixURL option was removed, use Module.locateFile instead"),I(typeof e.read>"u","Module.read option was removed"),I(typeof e.readAsync>"u","Module.readAsync option was removed (modify readAsync in JS)"),I(typeof e.readBinary>"u","Module.readBinary option was removed (modify readBinary in JS)"),I(typeof e.setWindowTitle>"u","Module.setWindowTitle option was removed (modify emscripten_set_window_title in JS)"),I(typeof e.TOTAL_MEMORY>"u","Module.TOTAL_MEMORY has been renamed Module.INITIAL_MEMORY"),I(typeof e.ENVIRONMENT>"u","Module.ENVIRONMENT has been deprecated. To force the environment, use the ENVIRONMENT compile-time option (for example, -sENVIRONMENT=web or -sENVIRONMENT=node)"),I(typeof e.STACK_SIZE>"u","STACK_SIZE can no longer be set at runtime.  Use -sSTACK_SIZE at link time"),I(typeof e.wasmMemory>"u","Use of `wasmMemory` detected.  Use -sIMPORTED_MEMORY to define wasmMemory externally"),I(typeof e.INITIAL_MEMORY>"u","Detected runtime INITIAL_MEMORY setting.  Use -sIMPORTED_MEMORY to define wasmMemory dynamically"),e.addRunDependency=mt,e.removeRunDependency=bt,e.ccall=Nd,e.cwrap=bv,e.FS_createPreloadedFile=dn,e.FS_unlink=Mv,e.FS_createPath=Sv,e.FS_createDevice=Ev,e.FS=D,e.FS_createDataFile=Pe,e.FS_createLazyFile=wv,e.MEMFS=Jt;var Rv=["writeI53ToI64","writeI53ToI64Clamped","writeI53ToI64Signaling","writeI53ToU64Clamped","writeI53ToU64Signaling","readI53FromI64","readI53FromU64","convertI32PairToI53","convertI32PairToI53Checked","convertU32PairToI53","getTempRet0","zeroMemory","withStackSave","inetPton4","inetNtop4","inetPton6","inetNtop6","readSockaddr","writeSockaddr","emscriptenLog","runMainThreadEmAsm","jstoi_q","autoResumeAudioContext","getDynCaller","dynCall","handleException","runtimeKeepalivePush","runtimeKeepalivePop","callUserCallback","maybeExit","asmjsMangle","HandleAllocator","getNativeTypeSize","addOnInit","addOnPostCtor","addOnPreMain","addOnExit","STACK_SIZE","STACK_ALIGN","POINTER_SIZE","ASSERTIONS","uleb128Encode","sigToWasmTypes","generateFuncType","convertJsFunctionToWasm","getEmptyTableSlot","updateTableMap","getFunctionAddress","addFunction","removeFunction","reallyNegative","unSign","strLen","reSign","formatString","intArrayToString","stringToAscii","stringToNewUTF8","registerKeyEventCallback","maybeCStringToJsString","findEventTarget","getBoundingClientRect","fillMouseEventData","registerMouseEventCallback","registerWheelEventCallback","registerUiEventCallback","registerFocusEventCallback","fillDeviceOrientationEventData","registerDeviceOrientationEventCallback","fillDeviceMotionEventData","registerDeviceMotionEventCallback","screenOrientation","fillOrientationChangeEventData","registerOrientationChangeEventCallback","fillFullscreenChangeEventData","registerFullscreenChangeEventCallback","JSEvents_requestFullscreen","JSEvents_resizeCanvasForFullscreen","registerRestoreOldStyle","hideEverythingExceptGivenElement","restoreHiddenElements","setLetterbox","softFullscreenResizeWebGLRenderTarget","doRequestFullscreen","fillPointerlockChangeEventData","registerPointerlockChangeEventCallback","registerPointerlockErrorEventCallback","requestPointerLock","fillVisibilityChangeEventData","registerVisibilityChangeEventCallback","registerTouchEventCallback","fillGamepadEventData","registerGamepadEventCallback","registerBeforeUnloadEventCallback","fillBatteryEventData","battery","registerBatteryEventCallback","setCanvasElementSize","getCanvasElementSize","jsStackTrace","getCallstack","convertPCtoSourceLocation","wasiRightsToMuslOFlags","wasiOFlagsToMuslOFlags","safeSetTimeout","setImmediateWrapped","safeRequestAnimationFrame","clearImmediateWrapped","registerPostMainLoop","registerPreMainLoop","getPromise","makePromise","idsToPromises","makePromiseCallback","Browser_asyncPrepareDataCounter","arraySum","addDays","getSocketFromFD","getSocketAddress","FS_mkdirTree","_setNetworkCallback","heapObjectForWebGLType","toTypedArrayIndex","webgl_enable_ANGLE_instanced_arrays","webgl_enable_OES_vertex_array_object","webgl_enable_WEBGL_draw_buffers","webgl_enable_WEBGL_multi_draw","webgl_enable_EXT_polygon_offset_clamp","webgl_enable_EXT_clip_control","webgl_enable_WEBGL_polygon_mode","emscriptenWebGLGet","computeUnpackAlignedImageSize","colorChannelsInGlTextureFormat","emscriptenWebGLGetTexPixelData","emscriptenWebGLGetUniform","webglGetUniformLocation","webglPrepareUniformLocationsBeforeFirstUse","webglGetLeftBracePos","emscriptenWebGLGetVertexAttrib","__glGetActiveAttribOrUniform","writeGLArray","registerWebGlEventCallback","runAndAbortIfError","ALLOC_NORMAL","ALLOC_STACK","allocate","writeStringToMemory","writeAsciiToMemory","demangle","stackTrace","getFunctionArgsName","createJsInvokerSignature","PureVirtualError","registerInheritedInstance","unregisterInheritedInstance","getInheritedInstanceCount","getLiveInheritedInstances","setDelayFunction","count_emval_handles"];Rv.forEach(Ut);var Pv=["run","out","err","callMain","abort","wasmMemory","wasmExports","HEAPF32","HEAPF64","HEAP8","HEAPU8","HEAP16","HEAPU16","HEAP32","HEAPU32","HEAP64","HEAPU64","writeStackCookie","checkStackCookie","INT53_MAX","INT53_MIN","bigintToI53Checked","stackSave","stackRestore","stackAlloc","setTempRet0","ptrToString","exitJS","getHeapMax","growMemory","ENV","ERRNO_CODES","strError","DNS","Protocols","Sockets","timers","warnOnce","readEmAsmArgsArray","readEmAsmArgs","runEmAsmFunction","getExecutableName","keepRuntimeAlive","asyncLoad","alignMemory","mmapAlloc","wasmTable","getUniqueRunDependency","noExitRuntime","addOnPreRun","addOnPostRun","freeTableIndexes","functionsInTableMap","setValue","getValue","PATH","PATH_FS","UTF8Decoder","UTF8ArrayToString","UTF8ToString","stringToUTF8Array","stringToUTF8","lengthBytesUTF8","intArrayFromString","AsciiToString","UTF16Decoder","UTF16ToString","stringToUTF16","lengthBytesUTF16","UTF32ToString","stringToUTF32","lengthBytesUTF32","stringToUTF8OnStack","writeArrayToMemory","JSEvents","specialHTMLTargets","findCanvasEventTarget","currentFullscreenStrategy","restoreOldWindowedStyle","UNWIND_CACHE","ExitStatus","getEnvStrings","checkWasiClock","doReadv","doWritev","initRandomFill","randomFill","emSetImmediate","emClearImmediate_deps","emClearImmediate","promiseMap","uncaughtExceptionCount","exceptionLast","exceptionCaught","ExceptionInfo","findMatchingCatch","getExceptionMessageCommon","Browser","requestFullscreen","requestFullScreen","setCanvasSize","getUserMedia","createContext","getPreloadedImageData__data","wget","MONTH_DAYS_REGULAR","MONTH_DAYS_LEAP","MONTH_DAYS_REGULAR_CUMULATIVE","MONTH_DAYS_LEAP_CUMULATIVE","isLeapYear","ydayFromDate","SYSCALLS","preloadPlugins","FS_modeStringToFlags","FS_getMode","FS_stdin_getChar_buffer","FS_stdin_getChar","FS_readFile","FS_root","FS_mounts","FS_devices","FS_streams","FS_nextInode","FS_nameTable","FS_currentPath","FS_initialized","FS_ignorePermissions","FS_filesystems","FS_syncFSRequests","FS_readFiles","FS_lookupPath","FS_getPath","FS_hashName","FS_hashAddNode","FS_hashRemoveNode","FS_lookupNode","FS_createNode","FS_destroyNode","FS_isRoot","FS_isMountpoint","FS_isFile","FS_isDir","FS_isLink","FS_isChrdev","FS_isBlkdev","FS_isFIFO","FS_isSocket","FS_flagsToPermissionString","FS_nodePermissions","FS_mayLookup","FS_mayCreate","FS_mayDelete","FS_mayOpen","FS_checkOpExists","FS_nextfd","FS_getStreamChecked","FS_getStream","FS_createStream","FS_closeStream","FS_dupStream","FS_doSetAttr","FS_chrdev_stream_ops","FS_major","FS_minor","FS_makedev","FS_registerDevice","FS_getDevice","FS_getMounts","FS_syncfs","FS_mount","FS_unmount","FS_lookup","FS_mknod","FS_statfs","FS_statfsStream","FS_statfsNode","FS_create","FS_mkdir","FS_mkdev","FS_symlink","FS_rename","FS_rmdir","FS_readdir","FS_readlink","FS_stat","FS_fstat","FS_lstat","FS_doChmod","FS_chmod","FS_lchmod","FS_fchmod","FS_doChown","FS_chown","FS_lchown","FS_fchown","FS_doTruncate","FS_truncate","FS_ftruncate","FS_utime","FS_open","FS_close","FS_isClosed","FS_llseek","FS_read","FS_write","FS_mmap","FS_msync","FS_ioctl","FS_writeFile","FS_cwd","FS_chdir","FS_createDefaultDirectories","FS_createDefaultDevices","FS_createSpecialDirectories","FS_createStandardStreams","FS_staticInit","FS_init","FS_quit","FS_findObject","FS_analyzePath","FS_createFile","FS_forceLoadFile","FS_absolutePath","FS_createFolder","FS_createLink","FS_joinPath","FS_mmapAlloc","FS_standardizePath","TTY","PIPEFS","SOCKFS","tempFixedLengthArray","miniTempWebGLFloatBuffers","miniTempWebGLIntBuffers","GL","AL","GLUT","EGL","GLEW","IDBStore","SDL","SDL_gfx","allocateUTF8","allocateUTF8OnStack","print","printErr","jstoi_s","InternalError","BindingError","throwInternalError","throwBindingError","registeredTypes","awaitingDependencies","typeDependencies","tupleRegistrations","structRegistrations","sharedRegisterType","whenDependentTypesAreResolved","getTypeName","getFunctionName","heap32VectorToArray","requireRegisteredType","usesDestructorStack","checkArgCount","getRequiredArgCount","createJsInvoker","UnboundTypeError","GenericWireTypeSize","EmValType","EmValOptionalType","throwUnboundTypeError","ensureOverloadTable","exposePublicSymbol","replacePublicSymbol","createNamedFunction","embindRepr","registeredInstances","getBasestPointer","getInheritedInstance","registeredPointers","registerType","integerReadValueFromPointer","enumReadValueFromPointer","floatReadValueFromPointer","assertIntegerRange","readPointer","runDestructors","craftInvokerFunction","embind__requireFunction","genericPointerToWireType","constNoSmartPtrRawPointerToWireType","nonConstNoSmartPtrRawPointerToWireType","init_RegisteredPointer","RegisteredPointer","RegisteredPointer_fromWireType","runDestructor","releaseClassHandle","finalizationRegistry","detachFinalizer_deps","detachFinalizer","attachFinalizer","makeClassHandle","init_ClassHandle","ClassHandle","throwInstanceAlreadyDeleted","deletionQueue","flushPendingDeletes","delayFunction","RegisteredClass","shallowCopyInternalPointer","downcastPointer","upcastPointer","validateThis","char_0","char_9","makeLegalFunctionName","emval_freelist","emval_handles","emval_symbols","getStringOrSymbol","Emval","emval_get_global","emval_returnValue","emval_lookupTypes","emval_methodCallers","emval_addMethodCaller"];Pv.forEach(pt),e.incrementExceptionRefcount=Tv,e.decrementExceptionRefcount=Av,e.getExceptionMessage=Od;function Iv(){X("fetchSettings")}var kd={707192:()=>{typeof e<"u"&&"mjDISABLESTRING mjENABLESTRING mjFRAMESTRING mjLABELSTRING mjRNDSTRING mjTIMERSTRING mjVISSTRING".split(" ").forEach(function(o){Object.defineProperty(e,o,{get:function(){return e["get_"+o]()},set:function(c){},enumerable:!0,configurable:!0})})}},Bd=Y("___getTypeName"),Yh=Y("_malloc"),Dv=Y("___cxa_free_exception"),jh=Y("_fflush"),hi=Y("_free"),Zh=Y("_emscripten_stack_get_end"),Fv=Y("_emscripten_stack_get_base"),zd=Y("_strerror"),wt=Y("_setThrew"),Vd=Y("__emscripten_tempret_set"),Hd=Y("_emscripten_stack_init"),Lv=Y("_emscripten_stack_get_free"),Gd=Y("__emscripten_stack_restore"),Wd=Y("__emscripten_stack_alloc"),Xd=Y("_emscripten_stack_get_current"),Jh=Y("___cxa_decrement_exception_refcount"),ec=Y("___cxa_increment_exception_refcount"),qd=Y("___get_exception_message"),$d=Y("___cxa_can_catch"),Yd=Y("___cxa_get_exception_ptr");function Uv(o){Bd=Gt("__getTypeName",1),Yh=Gt("malloc",1),Dv=Gt("__cxa_free_exception",1),jh=Gt("fflush",1),hi=Gt("free",1),Zh=o.emscripten_stack_get_end,Fv=o.emscripten_stack_get_base,zd=Gt("strerror",1),wt=Gt("setThrew",2),Vd=Gt("_emscripten_tempret_set",1),Hd=o.emscripten_stack_init,Lv=o.emscripten_stack_get_free,Gd=o._emscripten_stack_restore,Wd=o._emscripten_stack_alloc,Xd=o.emscripten_stack_get_current,Jh=Gt("__cxa_decrement_exception_refcount",1),ec=Gt("__cxa_increment_exception_refcount",1),qd=Gt("__get_exception_message",3),$d=Gt("__cxa_can_catch",3),Yd=Gt("__cxa_get_exception_ptr",1)}var jd={__assert_fail:Zi,__cxa_begin_catch:ka,__cxa_current_primary_exception:ys,__cxa_end_catch:xs,__cxa_find_matching_catch_2:Lh,__cxa_find_matching_catch_3:Uh,__cxa_find_matching_catch_4:Nh,__cxa_rethrow:Ba,__cxa_rethrow_primary_exception:Oh,__cxa_throw:k,__cxa_uncaught_exceptions:tt,__resumeException:lt,__syscall_dup3:on,__syscall_fcntl64:Ji,__syscall_fstat64:x0,__syscall_ioctl:b0,__syscall_lstat64:S0,__syscall_newfstatat:M0,__syscall_openat:w0,__syscall_stat64:E0,_abort_js:T0,_embind_register_bigint:C0,_embind_register_bool:R0,_embind_register_class:$0,_embind_register_class_class_function:J0,_embind_register_class_constructor:K0,_embind_register_class_function:Q0,_embind_register_class_property:t_,_embind_register_constant:e_,_embind_register_emval:Td,_embind_register_enum:i_,_embind_register_enum_value:r_,_embind_register_float:o_,_embind_register_function:a_,_embind_register_integer:c_,_embind_register_memory_view:l_,_embind_register_optional:u_,_embind_register_std_string:f_,_embind_register_std_wstring:y_,_embind_register_user_type:x_,_embind_register_void:b_,_emscripten_throw_longjmp:S_,_emval_as:M_,_emval_as_int64:w_,_emval_call:E_,_emval_call_method:A_,_emval_decref:Wh,_emval_get_global:C_,_emval_get_method_caller:I_,_emval_get_property:D_,_emval_incref:F_,_emval_is_number:L_,_emval_is_string:U_,_emval_new_array:N_,_emval_new_cstring:O_,_emval_run_destructors:k_,_emval_take_value:B_,_emval_throw:z_,_localtime_js:q_,_mktime_js:$_,_tzset_js:Y_,clock_time_get:J_,emscripten_asm_const_int:tv,emscripten_date_now:Dd,emscripten_get_heap_max:ev,emscripten_get_now:Id,emscripten_resize_heap:rv,environ_get:ov,environ_sizes_get:av,exit:hv,fd_close:uv,fd_read:dv,fd_seek:pv,fd_write:gv,invoke_ddd:px,invoke_dddi:Ty,invoke_dddidi:Ay,invoke_ddidi:Ey,invoke_di:Cy,invoke_didd:ix,invoke_dii:gy,invoke_diii:Zv,invoke_diiii:wy,invoke_diiiidd:Sy,invoke_diiiidi:Qv,invoke_diiiii:Wv,invoke_diiiiii:sy,invoke_diiiiiii:Ry,invoke_diiiiiiiii:iy,invoke_diiiiiiiiiiii:ry,invoke_fiii:Sx,invoke_i:Xv,invoke_id:Hy,invoke_ii:kv,invoke_iid:By,invoke_iidiii:dy,invoke_iidiiid:uy,invoke_iidiiiiidi:py,invoke_iii:Nv,invoke_iiid:my,invoke_iiididdddddd:fy,invoke_iiidiiiiiiii:hy,invoke_iiii:Vv,invoke_iiiidddiiiii:Iy,invoke_iiiii:jv,invoke_iiiiid:tx,invoke_iiiiii:$y,invoke_iiiiiii:Vy,invoke_iiiiiiii:ky,invoke_iiiiiiiidd:ex,invoke_iiiiiiiii:by,invoke_iiiiiiiiid:dx,invoke_iiiiiiiiii:Xy,invoke_iiiiiiiiiidddiiiiiiiii:ly,invoke_iiiiiiiiiii:Gy,invoke_iiiiiiiiiiii:Mx,invoke_iiiiiiiiiiiii:bx,invoke_iiiiiiiiiiiiii:ox,invoke_iiij:qy,invoke_iiji:Wy,invoke_j:yx,invoke_ji:ux,invoke_jiiii:Yy,invoke_jij:ax,invoke_v:zv,invoke_vi:Bv,invoke_vid:zy,invoke_viddd:jy,invoke_vidddd:Zy,invoke_vidi:My,invoke_vidiii:ay,invoke_vif:_x,invoke_vii:Gv,invoke_viid:yy,invoke_viiddidi:Qy,invoke_viiddii:Py,invoke_viidi:vy,invoke_viidii:Kv,invoke_viidiii:Ny,invoke_viidiiid:Ly,invoke_viidiiiii:cy,invoke_viidiiiiidi:Oy,invoke_viidiiiiiiii:oy,invoke_viii:Ov,invoke_viiid:ey,invoke_viiidd:Jy,invoke_viiidi:_y,invoke_viiididdddddd:Uy,invoke_viiidiiiiiiii:Fy,invoke_viiii:$v,invoke_viiiiddd:Ky,invoke_viiiidi:mx,invoke_viiiifi:gx,invoke_viiiii:Hv,invoke_viiiiid:ty,invoke_viiiiii:qv,invoke_viiiiiii:Jv,invoke_viiiiiiii:xy,invoke_viiiiiiiii:nx,invoke_viiiiiiiiii:rx,invoke_viiiiiiiiiidddiiiiiiiii:Dy,invoke_viiiiiiiiiiid:ny,invoke_viiiiiiiiiiii:fx,invoke_viiiiiiiiiiiii:cx,invoke_viiiiiiiiiiiiii:lx,invoke_viiiiiiiiiiiiiii:wx,invoke_viiiiiiiiiiiiiiiiii:hx,invoke_viiij:Yv,invoke_viij:vx,invoke_viijii:xx,invoke_vij:sx,llvm_eh_typeid_for:_v},qr=await zt();function Nv(o,c,m){var v=gt();try{return Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function Ov(o,c,m,v){var M=gt();try{Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function kv(o,c){var m=gt();try{return Tt(o)(c)}catch(v){if(ct(m),!(v instanceof U))throw v;wt(1,0)}}function Bv(o,c){var m=gt();try{Tt(o)(c)}catch(v){if(ct(m),!(v instanceof U))throw v;wt(1,0)}}function zv(o){var c=gt();try{Tt(o)()}catch(m){if(ct(c),!(m instanceof U))throw m;wt(1,0)}}function Vv(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function Hv(o,c,m,v,M,T){var F=gt();try{Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function Gv(o,c,m){var v=gt();try{Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function Wv(o,c,m,v,M,T){var F=gt();try{return Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function Xv(o){var c=gt();try{return Tt(o)()}catch(m){if(ct(c),!(m instanceof U))throw m;wt(1,0)}}function qv(o,c,m,v,M,T,F){var O=gt();try{Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function $v(o,c,m,v,M){var T=gt();try{Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function Yv(o,c,m,v,M){var T=gt();try{Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function jv(o,c,m,v,M){var T=gt();try{return Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function Zv(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function Jv(o,c,m,v,M,T,F,O){var V=gt();try{Tt(o)(c,m,v,M,T,F,O)}catch(J){if(ct(V),!(J instanceof U))throw J;wt(1,0)}}function Kv(o,c,m,v,M,T){var F=gt();try{Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function Qv(o,c,m,v,M,T,F){var O=gt();try{return Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function ty(o,c,m,v,M,T,F){var O=gt();try{Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function ey(o,c,m,v,M){var T=gt();try{Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function ny(o,c,m,v,M,T,F,O,V,J,st,ut,vt){var _t=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt)}catch(St){if(ct(_t),!(St instanceof U))throw St;wt(1,0)}}function iy(o,c,m,v,M,T,F,O,V,J){var st=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J)}catch(ut){if(ct(st),!(ut instanceof U))throw ut;wt(1,0)}}function ry(o,c,m,v,M,T,F,O,V,J,st,ut,vt){var _t=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt)}catch(St){if(ct(_t),!(St instanceof U))throw St;wt(1,0)}}function sy(o,c,m,v,M,T,F){var O=gt();try{return Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function oy(o,c,m,v,M,T,F,O,V,J,st,ut){var vt=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut)}catch(_t){if(ct(vt),!(_t instanceof U))throw _t;wt(1,0)}}function ay(o,c,m,v,M,T){var F=gt();try{Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function cy(o,c,m,v,M,T,F,O,V){var J=gt();try{Tt(o)(c,m,v,M,T,F,O,V)}catch(st){if(ct(J),!(st instanceof U))throw st;wt(1,0)}}function ly(o,c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se,Me,be,Ve,Re,In,an){var kn=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se,Me,be,Ve,Re,In,an)}catch(Be){if(ct(kn),!(Be instanceof U))throw Be;wt(1,0)}}function hy(o,c,m,v,M,T,F,O,V,J,st,ut){var vt=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut)}catch(_t){if(ct(vt),!(_t instanceof U))throw _t;wt(1,0)}}function uy(o,c,m,v,M,T,F){var O=gt();try{return Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function fy(o,c,m,v,M,T,F,O,V,J,st,ut){var vt=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut)}catch(_t){if(ct(vt),!(_t instanceof U))throw _t;wt(1,0)}}function dy(o,c,m,v,M,T){var F=gt();try{return Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function py(o,c,m,v,M,T,F,O,V,J){var st=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J)}catch(ut){if(ct(st),!(ut instanceof U))throw ut;wt(1,0)}}function my(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function gy(o,c,m){var v=gt();try{return Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function _y(o,c,m,v,M,T){var F=gt();try{Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function vy(o,c,m,v,M){var T=gt();try{Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function yy(o,c,m,v){var M=gt();try{Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function xy(o,c,m,v,M,T,F,O,V){var J=gt();try{Tt(o)(c,m,v,M,T,F,O,V)}catch(st){if(ct(J),!(st instanceof U))throw st;wt(1,0)}}function by(o,c,m,v,M,T,F,O,V){var J=gt();try{return Tt(o)(c,m,v,M,T,F,O,V)}catch(st){if(ct(J),!(st instanceof U))throw st;wt(1,0)}}function Sy(o,c,m,v,M,T,F){var O=gt();try{return Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function My(o,c,m,v){var M=gt();try{Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function wy(o,c,m,v,M){var T=gt();try{return Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function Ey(o,c,m,v,M){var T=gt();try{return Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function Ty(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function Ay(o,c,m,v,M,T){var F=gt();try{return Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function Cy(o,c){var m=gt();try{return Tt(o)(c)}catch(v){if(ct(m),!(v instanceof U))throw v;wt(1,0)}}function Ry(o,c,m,v,M,T,F,O){var V=gt();try{return Tt(o)(c,m,v,M,T,F,O)}catch(J){if(ct(V),!(J instanceof U))throw J;wt(1,0)}}function Py(o,c,m,v,M,T,F){var O=gt();try{Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function Iy(o,c,m,v,M,T,F,O,V,J,st,ut){var vt=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut)}catch(_t){if(ct(vt),!(_t instanceof U))throw _t;wt(1,0)}}function Dy(o,c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se,Me,be,Ve,Re,In,an,kn){var Be=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se,Me,be,Ve,Re,In,an,kn)}catch(wo){if(ct(Be),!(wo instanceof U))throw wo;wt(1,0)}}function Fy(o,c,m,v,M,T,F,O,V,J,st,ut,vt){var _t=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt)}catch(St){if(ct(_t),!(St instanceof U))throw St;wt(1,0)}}function Ly(o,c,m,v,M,T,F,O){var V=gt();try{Tt(o)(c,m,v,M,T,F,O)}catch(J){if(ct(V),!(J instanceof U))throw J;wt(1,0)}}function Uy(o,c,m,v,M,T,F,O,V,J,st,ut,vt){var _t=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt)}catch(St){if(ct(_t),!(St instanceof U))throw St;wt(1,0)}}function Ny(o,c,m,v,M,T,F){var O=gt();try{Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function Oy(o,c,m,v,M,T,F,O,V,J,st){var ut=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st)}catch(vt){if(ct(ut),!(vt instanceof U))throw vt;wt(1,0)}}function ky(o,c,m,v,M,T,F,O){var V=gt();try{return Tt(o)(c,m,v,M,T,F,O)}catch(J){if(ct(V),!(J instanceof U))throw J;wt(1,0)}}function By(o,c,m){var v=gt();try{return Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function zy(o,c,m){var v=gt();try{Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function Vy(o,c,m,v,M,T,F){var O=gt();try{return Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function Hy(o,c){var m=gt();try{return Tt(o)(c)}catch(v){if(ct(m),!(v instanceof U))throw v;wt(1,0)}}function Gy(o,c,m,v,M,T,F,O,V,J,st){var ut=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st)}catch(vt){if(ct(ut),!(vt instanceof U))throw vt;wt(1,0)}}function Wy(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function Xy(o,c,m,v,M,T,F,O,V,J){var st=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J)}catch(ut){if(ct(st),!(ut instanceof U))throw ut;wt(1,0)}}function qy(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function $y(o,c,m,v,M,T){var F=gt();try{return Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function Yy(o,c,m,v,M){var T=gt();try{return Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;return wt(1,0),0n}}function jy(o,c,m,v,M){var T=gt();try{Tt(o)(c,m,v,M)}catch(F){if(ct(T),!(F instanceof U))throw F;wt(1,0)}}function Zy(o,c,m,v,M,T){var F=gt();try{Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function Jy(o,c,m,v,M,T){var F=gt();try{Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function Ky(o,c,m,v,M,T,F,O){var V=gt();try{Tt(o)(c,m,v,M,T,F,O)}catch(J){if(ct(V),!(J instanceof U))throw J;wt(1,0)}}function Qy(o,c,m,v,M,T,F,O){var V=gt();try{Tt(o)(c,m,v,M,T,F,O)}catch(J){if(ct(V),!(J instanceof U))throw J;wt(1,0)}}function tx(o,c,m,v,M,T){var F=gt();try{return Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function ex(o,c,m,v,M,T,F,O,V,J){var st=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J)}catch(ut){if(ct(st),!(ut instanceof U))throw ut;wt(1,0)}}function nx(o,c,m,v,M,T,F,O,V,J){var st=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J)}catch(ut){if(ct(st),!(ut instanceof U))throw ut;wt(1,0)}}function ix(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function rx(o,c,m,v,M,T,F,O,V,J,st){var ut=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st)}catch(vt){if(ct(ut),!(vt instanceof U))throw vt;wt(1,0)}}function sx(o,c,m){var v=gt();try{Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function ox(o,c,m,v,M,T,F,O,V,J,st,ut,vt,_t){var St=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt,_t)}catch(se){if(ct(St),!(se instanceof U))throw se;wt(1,0)}}function ax(o,c,m){var v=gt();try{return Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;return wt(1,0),0n}}function cx(o,c,m,v,M,T,F,O,V,J,st,ut,vt,_t){var St=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt,_t)}catch(se){if(ct(St),!(se instanceof U))throw se;wt(1,0)}}function lx(o,c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St){var se=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St)}catch(Me){if(ct(se),!(Me instanceof U))throw Me;wt(1,0)}}function hx(o,c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se,Me,be,Ve){var Re=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se,Me,be,Ve)}catch(In){if(ct(Re),!(In instanceof U))throw In;wt(1,0)}}function ux(o,c){var m=gt();try{return Tt(o)(c)}catch(v){if(ct(m),!(v instanceof U))throw v;return wt(1,0),0n}}function fx(o,c,m,v,M,T,F,O,V,J,st,ut,vt){var _t=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt)}catch(St){if(ct(_t),!(St instanceof U))throw St;wt(1,0)}}function dx(o,c,m,v,M,T,F,O,V,J){var st=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J)}catch(ut){if(ct(st),!(ut instanceof U))throw ut;wt(1,0)}}function px(o,c,m){var v=gt();try{return Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function mx(o,c,m,v,M,T,F){var O=gt();try{Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function gx(o,c,m,v,M,T,F){var O=gt();try{Tt(o)(c,m,v,M,T,F)}catch(V){if(ct(O),!(V instanceof U))throw V;wt(1,0)}}function _x(o,c,m){var v=gt();try{Tt(o)(c,m)}catch(M){if(ct(v),!(M instanceof U))throw M;wt(1,0)}}function vx(o,c,m,v){var M=gt();try{Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function yx(o){var c=gt();try{return Tt(o)()}catch(m){if(ct(c),!(m instanceof U))throw m;return wt(1,0),0n}}function xx(o,c,m,v,M,T){var F=gt();try{Tt(o)(c,m,v,M,T)}catch(O){if(ct(F),!(O instanceof U))throw O;wt(1,0)}}function bx(o,c,m,v,M,T,F,O,V,J,st,ut,vt){var _t=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt)}catch(St){if(ct(_t),!(St instanceof U))throw St;wt(1,0)}}function Sx(o,c,m,v){var M=gt();try{return Tt(o)(c,m,v)}catch(T){if(ct(M),!(T instanceof U))throw T;wt(1,0)}}function Mx(o,c,m,v,M,T,F,O,V,J,st,ut){var vt=gt();try{return Tt(o)(c,m,v,M,T,F,O,V,J,st,ut)}catch(_t){if(ct(vt),!(_t instanceof U))throw _t;wt(1,0)}}function wx(o,c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se){var Me=gt();try{Tt(o)(c,m,v,M,T,F,O,V,J,st,ut,vt,_t,St,se)}catch(be){if(ct(Me),!(be instanceof U))throw be;wt(1,0)}}var Zd;function Ex(){Hd(),P()}function Kh(){if(ne>0){z=Kh;return}if(Ex(),ht(),ne>0){z=Kh;return}function o(){I(!Zd),Zd=!0,e.calledRun=!0,!C&&(Ft(),It?.(e),e.onRuntimeInitialized?.(),q("onRuntimeInitialized"),I(!e._main,'compiled without a main, but one is present. if you added it from JS, use Module["onRuntimeInitialized"]'),de())}e.setStatus?(e.setStatus("Running..."),setTimeout(()=>{setTimeout(()=>e.setStatus(""),1),o()},1)):o(),B()}function Tx(){var o=E,c=S,m=!1;E=S=v=>{m=!0};try{jh(0),["stdout","stderr"].forEach(v=>{var M=D.analyzePath("/dev/"+v);if(M){var T=M.object,F=T.rdev,O=pe.ttys[F];O?.output?.length&&(m=!0)}})}catch{}E=o,S=c,m&&ye("stdio streams had content in them that was not flushed. you should set EXIT_RUNTIME to 1 (see the Emscripten FAQ), or make sure to emit a newline when you printf etc.")}function Ax(){if(e.preInit)for(typeof e.preInit=="function"&&(e.preInit=[e.preInit]);e.preInit.length>0;)e.preInit.shift()();q("preInit")}Ax(),Kh(),Ht?t=e:t=new Promise((o,c)=>{It=o,Ot=c});for(let o of Object.keys(e))o in i||Object.defineProperty(i,o,{configurable:!0,get(){at(`Access to module property ('${o}') is no longer possible via the module constructor argument; Instead, use the result of the module constructor.`)}});return t}),Hp=y1;async function iA(){let i=await fetch(new URL("engine.wasm",import.meta.url));if(!i.ok)throw Error("Unable to load the MuJoCo engine ("+i.status+")");return await Hp({wasmBinary:new Uint8Array(await i.arrayBuffer())})}var _m=0,ff=1,vm=2;var df=1,ym=2,$i=3,Mi=0,fn=1,Rn=2,lr=0,os=1,pf=2,mf=3,gf=4,xm=5,Er=100,bm=101,Sm=102,Mm=103,wm=104,Em=200,Tm=201,Am=202,Cm=203,Yc=204,jc=205,Rm=206,Pm=207,Im=208,Dm=209,Fm=210,Lm=211,Um=212,Nm=213,Om=214,Sl=0,Ml=1,wl=2,as=3,El=4,Tl=5,Al=6,Cl=7,Rl=0,km=1,Bm=2,hr=0,zm=1,Vm=2,Hm=3,Gm=4,Wm=5,Xm=6,qm=7;var _f=300,us=301,fs=302,Pl=303,Il=304,ba=306,Tr=1e3,wr=1001,Zc=1002,Un=1003,$m=1004;var Sa=1005;var Tn=1006,Dl=1007;var oi=1008;var Ci=1009,vf=1010,yf=1011,io=1012,Fl=1013,Ir=1014,Ri=1015,ro=1016,Ll=1017,Ul=1018,so=1020,xf=35902,bf=35899,Sf=1021,Mf=1022,xn=1023,Zs=1026,oo=1027,Nl=1028,Ol=1029,wf=1030,kl=1031;var Bl=1033,Ma=33776,wa=33777,Ea=33778,Ta=33779,zl=35840,Vl=35841,Hl=35842,Gl=35843,Wl=36196,Xl=37492,ql=37496,$l=37808,Yl=37809,jl=37810,Zl=37811,Jl=37812,Kl=37813,Ql=37814,th=37815,eh=37816,nh=37817,ih=37818,rh=37819,sh=37820,oh=37821,ah=36492,ch=36494,lh=36495,hh=36283,uh=36284,fh=36285,dh=36286;var jo=2300,Jc=2301,$c=2302,$u=2400,Yu=2401,ju=2402;var Ym=3200,jm=3201;var ph=0,Zm=1,ur="",wn="srgb",cs="srgb-linear",Zo="linear",Fe="srgb";var ss=7680;var Zu=519,Jm=512,Km=513,Qm=514,Ef=515,tg=516,eg=517,ng=518,ig=519,Ju=35044,x1=35048;var Tf="300 es",bi=2e3,Jo=2001;var cr=class{addEventListener(t,e){this._listeners===void 0&&(this._listeners={});let n=this._listeners;n[t]===void 0&&(n[t]=[]),n[t].indexOf(e)===-1&&n[t].push(e)}hasEventListener(t,e){let n=this._listeners;return n===void 0?!1:n[t]!==void 0&&n[t].indexOf(e)!==-1}removeEventListener(t,e){let n=this._listeners;if(n===void 0)return;let r=n[t];if(r!==void 0){let s=r.indexOf(e);s!==-1&&r.splice(s,1)}}dispatchEvent(t){let e=this._listeners;if(e===void 0)return;let n=e[t.type];if(n!==void 0){t.target=this;let r=n.slice(0);for(let s=0,a=r.length;s<a;s++)r[s].call(this,t);t.target=null}}},_n=["00","01","02","03","04","05","06","07","08","09","0a","0b","0c","0d","0e","0f","10","11","12","13","14","15","16","17","18","19","1a","1b","1c","1d","1e","1f","20","21","22","23","24","25","26","27","28","29","2a","2b","2c","2d","2e","2f","30","31","32","33","34","35","36","37","38","39","3a","3b","3c","3d","3e","3f","40","41","42","43","44","45","46","47","48","49","4a","4b","4c","4d","4e","4f","50","51","52","53","54","55","56","57","58","59","5a","5b","5c","5d","5e","5f","60","61","62","63","64","65","66","67","68","69","6a","6b","6c","6d","6e","6f","70","71","72","73","74","75","76","77","78","79","7a","7b","7c","7d","7e","7f","80","81","82","83","84","85","86","87","88","89","8a","8b","8c","8d","8e","8f","90","91","92","93","94","95","96","97","98","99","9a","9b","9c","9d","9e","9f","a0","a1","a2","a3","a4","a5","a6","a7","a8","a9","aa","ab","ac","ad","ae","af","b0","b1","b2","b3","b4","b5","b6","b7","b8","b9","ba","bb","bc","bd","be","bf","c0","c1","c2","c3","c4","c5","c6","c7","c8","c9","ca","cb","cc","cd","ce","cf","d0","d1","d2","d3","d4","d5","d6","d7","d8","d9","da","db","dc","dd","de","df","e0","e1","e2","e3","e4","e5","e6","e7","e8","e9","ea","eb","ec","ed","ee","ef","f0","f1","f2","f3","f4","f5","f6","f7","f8","f9","fa","fb","fc","fd","fe","ff"];var bu=Math.PI/180,Kc=180/Math.PI;function Aa(){let i=Math.random()*4294967295|0,t=Math.random()*4294967295|0,e=Math.random()*4294967295|0,n=Math.random()*4294967295|0;return(_n[i&255]+_n[i>>8&255]+_n[i>>16&255]+_n[i>>24&255]+"-"+_n[t&255]+_n[t>>8&255]+"-"+_n[t>>16&15|64]+_n[t>>24&255]+"-"+_n[e&63|128]+_n[e>>8&255]+"-"+_n[e>>16&255]+_n[e>>24&255]+_n[n&255]+_n[n>>8&255]+_n[n>>16&255]+_n[n>>24&255]).toLowerCase()}function Ee(i,t,e){return Math.max(t,Math.min(e,i))}function b1(i,t){return(i%t+t)%t}function Su(i,t,e){return(1-e)*i+e*t}function zo(i,t){switch(t.constructor){case Float32Array:return i;case Uint32Array:return i/4294967295;case Uint16Array:return i/65535;case Uint8Array:return i/255;case Int32Array:return Math.max(i/2147483647,-1);case Int16Array:return Math.max(i/32767,-1);case Int8Array:return Math.max(i/127,-1);default:throw new Error("Invalid component type.")}}function Ln(i,t){switch(t.constructor){case Float32Array:return i;case Uint32Array:return Math.round(i*4294967295);case Uint16Array:return Math.round(i*65535);case Uint8Array:return Math.round(i*255);case Int32Array:return Math.round(i*2147483647);case Int16Array:return Math.round(i*32767);case Int8Array:return Math.round(i*127);default:throw new Error("Invalid component type.")}}var me=class i{constructor(t=0,e=0){i.prototype.isVector2=!0,this.x=t,this.y=e}get width(){return this.x}set width(t){this.x=t}get height(){return this.y}set height(t){this.y=t}set(t,e){return this.x=t,this.y=e,this}setScalar(t){return this.x=t,this.y=t,this}setX(t){return this.x=t,this}setY(t){return this.y=t,this}setComponent(t,e){switch(t){case 0:this.x=e;break;case 1:this.y=e;break;default:throw new Error("index is out of range: "+t)}return this}getComponent(t){switch(t){case 0:return this.x;case 1:return this.y;default:throw new Error("index is out of range: "+t)}}clone(){return new this.constructor(this.x,this.y)}copy(t){return this.x=t.x,this.y=t.y,this}add(t){return this.x+=t.x,this.y+=t.y,this}addScalar(t){return this.x+=t,this.y+=t,this}addVectors(t,e){return this.x=t.x+e.x,this.y=t.y+e.y,this}addScaledVector(t,e){return this.x+=t.x*e,this.y+=t.y*e,this}sub(t){return this.x-=t.x,this.y-=t.y,this}subScalar(t){return this.x-=t,this.y-=t,this}subVectors(t,e){return this.x=t.x-e.x,this.y=t.y-e.y,this}multiply(t){return this.x*=t.x,this.y*=t.y,this}multiplyScalar(t){return this.x*=t,this.y*=t,this}divide(t){return this.x/=t.x,this.y/=t.y,this}divideScalar(t){return this.multiplyScalar(1/t)}applyMatrix3(t){let e=this.x,n=this.y,r=t.elements;return this.x=r[0]*e+r[3]*n+r[6],this.y=r[1]*e+r[4]*n+r[7],this}min(t){return this.x=Math.min(this.x,t.x),this.y=Math.min(this.y,t.y),this}max(t){return this.x=Math.max(this.x,t.x),this.y=Math.max(this.y,t.y),this}clamp(t,e){return this.x=Ee(this.x,t.x,e.x),this.y=Ee(this.y,t.y,e.y),this}clampScalar(t,e){return this.x=Ee(this.x,t,e),this.y=Ee(this.y,t,e),this}clampLength(t,e){let n=this.length();return this.divideScalar(n||1).multiplyScalar(Ee(n,t,e))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this}negate(){return this.x=-this.x,this.y=-this.y,this}dot(t){return this.x*t.x+this.y*t.y}cross(t){return this.x*t.y-this.y*t.x}lengthSq(){return this.x*this.x+this.y*this.y}length(){return Math.sqrt(this.x*this.x+this.y*this.y)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)}normalize(){return this.divideScalar(this.length()||1)}angle(){return Math.atan2(-this.y,-this.x)+Math.PI}angleTo(t){let e=Math.sqrt(this.lengthSq()*t.lengthSq());if(e===0)return Math.PI/2;let n=this.dot(t)/e;return Math.acos(Ee(n,-1,1))}distanceTo(t){return Math.sqrt(this.distanceToSquared(t))}distanceToSquared(t){let e=this.x-t.x,n=this.y-t.y;return e*e+n*n}manhattanDistanceTo(t){return Math.abs(this.x-t.x)+Math.abs(this.y-t.y)}setLength(t){return this.normalize().multiplyScalar(t)}lerp(t,e){return this.x+=(t.x-this.x)*e,this.y+=(t.y-this.y)*e,this}lerpVectors(t,e,n){return this.x=t.x+(e.x-t.x)*n,this.y=t.y+(e.y-t.y)*n,this}equals(t){return t.x===this.x&&t.y===this.y}fromArray(t,e=0){return this.x=t[e],this.y=t[e+1],this}toArray(t=[],e=0){return t[e]=this.x,t[e+1]=this.y,t}fromBufferAttribute(t,e){return this.x=t.getX(e),this.y=t.getY(e),this}rotateAround(t,e){let n=Math.cos(e),r=Math.sin(e),s=this.x-t.x,a=this.y-t.y;return this.x=s*n-a*r+t.x,this.y=s*r+a*n+t.y,this}random(){return this.x=Math.random(),this.y=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y}},si=class{constructor(t=0,e=0,n=0,r=1){this.isQuaternion=!0,this._x=t,this._y=e,this._z=n,this._w=r}static slerpFlat(t,e,n,r,s,a,l){let u=n[r+0],h=n[r+1],d=n[r+2],f=n[r+3],p=s[a+0],g=s[a+1],x=s[a+2],b=s[a+3];if(l===0){t[e+0]=u,t[e+1]=h,t[e+2]=d,t[e+3]=f;return}if(l===1){t[e+0]=p,t[e+1]=g,t[e+2]=x,t[e+3]=b;return}if(f!==b||u!==p||h!==g||d!==x){let y=1-l,_=u*p+h*g+d*x+f*b,w=_>=0?1:-1,E=1-_*_;if(E>Number.EPSILON){let A=Math.sqrt(E),C=Math.atan2(A,_*w);y=Math.sin(y*C)/A,l=Math.sin(l*C)/A}let S=l*w;if(u=u*y+p*S,h=h*y+g*S,d=d*y+x*S,f=f*y+b*S,y===1-l){let A=1/Math.sqrt(u*u+h*h+d*d+f*f);u*=A,h*=A,d*=A,f*=A}}t[e]=u,t[e+1]=h,t[e+2]=d,t[e+3]=f}static multiplyQuaternionsFlat(t,e,n,r,s,a){let l=n[r],u=n[r+1],h=n[r+2],d=n[r+3],f=s[a],p=s[a+1],g=s[a+2],x=s[a+3];return t[e]=l*x+d*f+u*g-h*p,t[e+1]=u*x+d*p+h*f-l*g,t[e+2]=h*x+d*g+l*p-u*f,t[e+3]=d*x-l*f-u*p-h*g,t}get x(){return this._x}set x(t){this._x=t,this._onChangeCallback()}get y(){return this._y}set y(t){this._y=t,this._onChangeCallback()}get z(){return this._z}set z(t){this._z=t,this._onChangeCallback()}get w(){return this._w}set w(t){this._w=t,this._onChangeCallback()}set(t,e,n,r){return this._x=t,this._y=e,this._z=n,this._w=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._w)}copy(t){return this._x=t.x,this._y=t.y,this._z=t.z,this._w=t.w,this._onChangeCallback(),this}setFromEuler(t,e=!0){let n=t._x,r=t._y,s=t._z,a=t._order,l=Math.cos,u=Math.sin,h=l(n/2),d=l(r/2),f=l(s/2),p=u(n/2),g=u(r/2),x=u(s/2);switch(a){case"XYZ":this._x=p*d*f+h*g*x,this._y=h*g*f-p*d*x,this._z=h*d*x+p*g*f,this._w=h*d*f-p*g*x;break;case"YXZ":this._x=p*d*f+h*g*x,this._y=h*g*f-p*d*x,this._z=h*d*x-p*g*f,this._w=h*d*f+p*g*x;break;case"ZXY":this._x=p*d*f-h*g*x,this._y=h*g*f+p*d*x,this._z=h*d*x+p*g*f,this._w=h*d*f-p*g*x;break;case"ZYX":this._x=p*d*f-h*g*x,this._y=h*g*f+p*d*x,this._z=h*d*x-p*g*f,this._w=h*d*f+p*g*x;break;case"YZX":this._x=p*d*f+h*g*x,this._y=h*g*f+p*d*x,this._z=h*d*x-p*g*f,this._w=h*d*f-p*g*x;break;case"XZY":this._x=p*d*f-h*g*x,this._y=h*g*f-p*d*x,this._z=h*d*x+p*g*f,this._w=h*d*f+p*g*x;break;default:console.warn("THREE.Quaternion: .setFromEuler() encountered an unknown order: "+a)}return e===!0&&this._onChangeCallback(),this}setFromAxisAngle(t,e){let n=e/2,r=Math.sin(n);return this._x=t.x*r,this._y=t.y*r,this._z=t.z*r,this._w=Math.cos(n),this._onChangeCallback(),this}setFromRotationMatrix(t){let e=t.elements,n=e[0],r=e[4],s=e[8],a=e[1],l=e[5],u=e[9],h=e[2],d=e[6],f=e[10],p=n+l+f;if(p>0){let g=.5/Math.sqrt(p+1);this._w=.25/g,this._x=(d-u)*g,this._y=(s-h)*g,this._z=(a-r)*g}else if(n>l&&n>f){let g=2*Math.sqrt(1+n-l-f);this._w=(d-u)/g,this._x=.25*g,this._y=(r+a)/g,this._z=(s+h)/g}else if(l>f){let g=2*Math.sqrt(1+l-n-f);this._w=(s-h)/g,this._x=(r+a)/g,this._y=.25*g,this._z=(u+d)/g}else{let g=2*Math.sqrt(1+f-n-l);this._w=(a-r)/g,this._x=(s+h)/g,this._y=(u+d)/g,this._z=.25*g}return this._onChangeCallback(),this}setFromUnitVectors(t,e){let n=t.dot(e)+1;return n<1e-8?(n=0,Math.abs(t.x)>Math.abs(t.z)?(this._x=-t.y,this._y=t.x,this._z=0,this._w=n):(this._x=0,this._y=-t.z,this._z=t.y,this._w=n)):(this._x=t.y*e.z-t.z*e.y,this._y=t.z*e.x-t.x*e.z,this._z=t.x*e.y-t.y*e.x,this._w=n),this.normalize()}angleTo(t){return 2*Math.acos(Math.abs(Ee(this.dot(t),-1,1)))}rotateTowards(t,e){let n=this.angleTo(t);if(n===0)return this;let r=Math.min(1,e/n);return this.slerp(t,r),this}identity(){return this.set(0,0,0,1)}invert(){return this.conjugate()}conjugate(){return this._x*=-1,this._y*=-1,this._z*=-1,this._onChangeCallback(),this}dot(t){return this._x*t._x+this._y*t._y+this._z*t._z+this._w*t._w}lengthSq(){return this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w}length(){return Math.sqrt(this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w)}normalize(){let t=this.length();return t===0?(this._x=0,this._y=0,this._z=0,this._w=1):(t=1/t,this._x=this._x*t,this._y=this._y*t,this._z=this._z*t,this._w=this._w*t),this._onChangeCallback(),this}multiply(t){return this.multiplyQuaternions(this,t)}premultiply(t){return this.multiplyQuaternions(t,this)}multiplyQuaternions(t,e){let n=t._x,r=t._y,s=t._z,a=t._w,l=e._x,u=e._y,h=e._z,d=e._w;return this._x=n*d+a*l+r*h-s*u,this._y=r*d+a*u+s*l-n*h,this._z=s*d+a*h+n*u-r*l,this._w=a*d-n*l-r*u-s*h,this._onChangeCallback(),this}slerp(t,e){if(e===0)return this;if(e===1)return this.copy(t);let n=this._x,r=this._y,s=this._z,a=this._w,l=a*t._w+n*t._x+r*t._y+s*t._z;if(l<0?(this._w=-t._w,this._x=-t._x,this._y=-t._y,this._z=-t._z,l=-l):this.copy(t),l>=1)return this._w=a,this._x=n,this._y=r,this._z=s,this;let u=1-l*l;if(u<=Number.EPSILON){let g=1-e;return this._w=g*a+e*this._w,this._x=g*n+e*this._x,this._y=g*r+e*this._y,this._z=g*s+e*this._z,this.normalize(),this}let h=Math.sqrt(u),d=Math.atan2(h,l),f=Math.sin((1-e)*d)/h,p=Math.sin(e*d)/h;return this._w=a*f+this._w*p,this._x=n*f+this._x*p,this._y=r*f+this._y*p,this._z=s*f+this._z*p,this._onChangeCallback(),this}slerpQuaternions(t,e,n){return this.copy(t).slerp(e,n)}random(){let t=2*Math.PI*Math.random(),e=2*Math.PI*Math.random(),n=Math.random(),r=Math.sqrt(1-n),s=Math.sqrt(n);return this.set(r*Math.sin(t),r*Math.cos(t),s*Math.sin(e),s*Math.cos(e))}equals(t){return t._x===this._x&&t._y===this._y&&t._z===this._z&&t._w===this._w}fromArray(t,e=0){return this._x=t[e],this._y=t[e+1],this._z=t[e+2],this._w=t[e+3],this._onChangeCallback(),this}toArray(t=[],e=0){return t[e]=this._x,t[e+1]=this._y,t[e+2]=this._z,t[e+3]=this._w,t}fromBufferAttribute(t,e){return this._x=t.getX(e),this._y=t.getY(e),this._z=t.getZ(e),this._w=t.getW(e),this._onChangeCallback(),this}toJSON(){return this.toArray()}_onChange(t){return this._onChangeCallback=t,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._w}},K=class i{constructor(t=0,e=0,n=0){i.prototype.isVector3=!0,this.x=t,this.y=e,this.z=n}set(t,e,n){return n===void 0&&(n=this.z),this.x=t,this.y=e,this.z=n,this}setScalar(t){return this.x=t,this.y=t,this.z=t,this}setX(t){return this.x=t,this}setY(t){return this.y=t,this}setZ(t){return this.z=t,this}setComponent(t,e){switch(t){case 0:this.x=e;break;case 1:this.y=e;break;case 2:this.z=e;break;default:throw new Error("index is out of range: "+t)}return this}getComponent(t){switch(t){case 0:return this.x;case 1:return this.y;case 2:return this.z;default:throw new Error("index is out of range: "+t)}}clone(){return new this.constructor(this.x,this.y,this.z)}copy(t){return this.x=t.x,this.y=t.y,this.z=t.z,this}add(t){return this.x+=t.x,this.y+=t.y,this.z+=t.z,this}addScalar(t){return this.x+=t,this.y+=t,this.z+=t,this}addVectors(t,e){return this.x=t.x+e.x,this.y=t.y+e.y,this.z=t.z+e.z,this}addScaledVector(t,e){return this.x+=t.x*e,this.y+=t.y*e,this.z+=t.z*e,this}sub(t){return this.x-=t.x,this.y-=t.y,this.z-=t.z,this}subScalar(t){return this.x-=t,this.y-=t,this.z-=t,this}subVectors(t,e){return this.x=t.x-e.x,this.y=t.y-e.y,this.z=t.z-e.z,this}multiply(t){return this.x*=t.x,this.y*=t.y,this.z*=t.z,this}multiplyScalar(t){return this.x*=t,this.y*=t,this.z*=t,this}multiplyVectors(t,e){return this.x=t.x*e.x,this.y=t.y*e.y,this.z=t.z*e.z,this}applyEuler(t){return this.applyQuaternion(Gp.setFromEuler(t))}applyAxisAngle(t,e){return this.applyQuaternion(Gp.setFromAxisAngle(t,e))}applyMatrix3(t){let e=this.x,n=this.y,r=this.z,s=t.elements;return this.x=s[0]*e+s[3]*n+s[6]*r,this.y=s[1]*e+s[4]*n+s[7]*r,this.z=s[2]*e+s[5]*n+s[8]*r,this}applyNormalMatrix(t){return this.applyMatrix3(t).normalize()}applyMatrix4(t){let e=this.x,n=this.y,r=this.z,s=t.elements,a=1/(s[3]*e+s[7]*n+s[11]*r+s[15]);return this.x=(s[0]*e+s[4]*n+s[8]*r+s[12])*a,this.y=(s[1]*e+s[5]*n+s[9]*r+s[13])*a,this.z=(s[2]*e+s[6]*n+s[10]*r+s[14])*a,this}applyQuaternion(t){let e=this.x,n=this.y,r=this.z,s=t.x,a=t.y,l=t.z,u=t.w,h=2*(a*r-l*n),d=2*(l*e-s*r),f=2*(s*n-a*e);return this.x=e+u*h+a*f-l*d,this.y=n+u*d+l*h-s*f,this.z=r+u*f+s*d-a*h,this}project(t){return this.applyMatrix4(t.matrixWorldInverse).applyMatrix4(t.projectionMatrix)}unproject(t){return this.applyMatrix4(t.projectionMatrixInverse).applyMatrix4(t.matrixWorld)}transformDirection(t){let e=this.x,n=this.y,r=this.z,s=t.elements;return this.x=s[0]*e+s[4]*n+s[8]*r,this.y=s[1]*e+s[5]*n+s[9]*r,this.z=s[2]*e+s[6]*n+s[10]*r,this.normalize()}divide(t){return this.x/=t.x,this.y/=t.y,this.z/=t.z,this}divideScalar(t){return this.multiplyScalar(1/t)}min(t){return this.x=Math.min(this.x,t.x),this.y=Math.min(this.y,t.y),this.z=Math.min(this.z,t.z),this}max(t){return this.x=Math.max(this.x,t.x),this.y=Math.max(this.y,t.y),this.z=Math.max(this.z,t.z),this}clamp(t,e){return this.x=Ee(this.x,t.x,e.x),this.y=Ee(this.y,t.y,e.y),this.z=Ee(this.z,t.z,e.z),this}clampScalar(t,e){return this.x=Ee(this.x,t,e),this.y=Ee(this.y,t,e),this.z=Ee(this.z,t,e),this}clampLength(t,e){let n=this.length();return this.divideScalar(n||1).multiplyScalar(Ee(n,t,e))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this}dot(t){return this.x*t.x+this.y*t.y+this.z*t.z}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)}normalize(){return this.divideScalar(this.length()||1)}setLength(t){return this.normalize().multiplyScalar(t)}lerp(t,e){return this.x+=(t.x-this.x)*e,this.y+=(t.y-this.y)*e,this.z+=(t.z-this.z)*e,this}lerpVectors(t,e,n){return this.x=t.x+(e.x-t.x)*n,this.y=t.y+(e.y-t.y)*n,this.z=t.z+(e.z-t.z)*n,this}cross(t){return this.crossVectors(this,t)}crossVectors(t,e){let n=t.x,r=t.y,s=t.z,a=e.x,l=e.y,u=e.z;return this.x=r*u-s*l,this.y=s*a-n*u,this.z=n*l-r*a,this}projectOnVector(t){let e=t.lengthSq();if(e===0)return this.set(0,0,0);let n=t.dot(this)/e;return this.copy(t).multiplyScalar(n)}projectOnPlane(t){return Mu.copy(this).projectOnVector(t),this.sub(Mu)}reflect(t){return this.sub(Mu.copy(t).multiplyScalar(2*this.dot(t)))}angleTo(t){let e=Math.sqrt(this.lengthSq()*t.lengthSq());if(e===0)return Math.PI/2;let n=this.dot(t)/e;return Math.acos(Ee(n,-1,1))}distanceTo(t){return Math.sqrt(this.distanceToSquared(t))}distanceToSquared(t){let e=this.x-t.x,n=this.y-t.y,r=this.z-t.z;return e*e+n*n+r*r}manhattanDistanceTo(t){return Math.abs(this.x-t.x)+Math.abs(this.y-t.y)+Math.abs(this.z-t.z)}setFromSpherical(t){return this.setFromSphericalCoords(t.radius,t.phi,t.theta)}setFromSphericalCoords(t,e,n){let r=Math.sin(e)*t;return this.x=r*Math.sin(n),this.y=Math.cos(e)*t,this.z=r*Math.cos(n),this}setFromCylindrical(t){return this.setFromCylindricalCoords(t.radius,t.theta,t.y)}setFromCylindricalCoords(t,e,n){return this.x=t*Math.sin(e),this.y=n,this.z=t*Math.cos(e),this}setFromMatrixPosition(t){let e=t.elements;return this.x=e[12],this.y=e[13],this.z=e[14],this}setFromMatrixScale(t){let e=this.setFromMatrixColumn(t,0).length(),n=this.setFromMatrixColumn(t,1).length(),r=this.setFromMatrixColumn(t,2).length();return this.x=e,this.y=n,this.z=r,this}setFromMatrixColumn(t,e){return this.fromArray(t.elements,e*4)}setFromMatrix3Column(t,e){return this.fromArray(t.elements,e*3)}setFromEuler(t){return this.x=t._x,this.y=t._y,this.z=t._z,this}setFromColor(t){return this.x=t.r,this.y=t.g,this.z=t.b,this}equals(t){return t.x===this.x&&t.y===this.y&&t.z===this.z}fromArray(t,e=0){return this.x=t[e],this.y=t[e+1],this.z=t[e+2],this}toArray(t=[],e=0){return t[e]=this.x,t[e+1]=this.y,t[e+2]=this.z,t}fromBufferAttribute(t,e){return this.x=t.getX(e),this.y=t.getY(e),this.z=t.getZ(e),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this}randomDirection(){let t=Math.random()*Math.PI*2,e=Math.random()*2-1,n=Math.sqrt(1-e*e);return this.x=n*Math.cos(t),this.y=e,this.z=n*Math.sin(t),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z}},Mu=new K,Gp=new si,_e=class i{constructor(t,e,n,r,s,a,l,u,h){i.prototype.isMatrix3=!0,this.elements=[1,0,0,0,1,0,0,0,1],t!==void 0&&this.set(t,e,n,r,s,a,l,u,h)}set(t,e,n,r,s,a,l,u,h){let d=this.elements;return d[0]=t,d[1]=r,d[2]=l,d[3]=e,d[4]=s,d[5]=u,d[6]=n,d[7]=a,d[8]=h,this}identity(){return this.set(1,0,0,0,1,0,0,0,1),this}copy(t){let e=this.elements,n=t.elements;return e[0]=n[0],e[1]=n[1],e[2]=n[2],e[3]=n[3],e[4]=n[4],e[5]=n[5],e[6]=n[6],e[7]=n[7],e[8]=n[8],this}extractBasis(t,e,n){return t.setFromMatrix3Column(this,0),e.setFromMatrix3Column(this,1),n.setFromMatrix3Column(this,2),this}setFromMatrix4(t){let e=t.elements;return this.set(e[0],e[4],e[8],e[1],e[5],e[9],e[2],e[6],e[10]),this}multiply(t){return this.multiplyMatrices(this,t)}premultiply(t){return this.multiplyMatrices(t,this)}multiplyMatrices(t,e){let n=t.elements,r=e.elements,s=this.elements,a=n[0],l=n[3],u=n[6],h=n[1],d=n[4],f=n[7],p=n[2],g=n[5],x=n[8],b=r[0],y=r[3],_=r[6],w=r[1],E=r[4],S=r[7],A=r[2],C=r[5],L=r[8];return s[0]=a*b+l*w+u*A,s[3]=a*y+l*E+u*C,s[6]=a*_+l*S+u*L,s[1]=h*b+d*w+f*A,s[4]=h*y+d*E+f*C,s[7]=h*_+d*S+f*L,s[2]=p*b+g*w+x*A,s[5]=p*y+g*E+x*C,s[8]=p*_+g*S+x*L,this}multiplyScalar(t){let e=this.elements;return e[0]*=t,e[3]*=t,e[6]*=t,e[1]*=t,e[4]*=t,e[7]*=t,e[2]*=t,e[5]*=t,e[8]*=t,this}determinant(){let t=this.elements,e=t[0],n=t[1],r=t[2],s=t[3],a=t[4],l=t[5],u=t[6],h=t[7],d=t[8];return e*a*d-e*l*h-n*s*d+n*l*u+r*s*h-r*a*u}invert(){let t=this.elements,e=t[0],n=t[1],r=t[2],s=t[3],a=t[4],l=t[5],u=t[6],h=t[7],d=t[8],f=d*a-l*h,p=l*u-d*s,g=h*s-a*u,x=e*f+n*p+r*g;if(x===0)return this.set(0,0,0,0,0,0,0,0,0);let b=1/x;return t[0]=f*b,t[1]=(r*h-d*n)*b,t[2]=(l*n-r*a)*b,t[3]=p*b,t[4]=(d*e-r*u)*b,t[5]=(r*s-l*e)*b,t[6]=g*b,t[7]=(n*u-h*e)*b,t[8]=(a*e-n*s)*b,this}transpose(){let t,e=this.elements;return t=e[1],e[1]=e[3],e[3]=t,t=e[2],e[2]=e[6],e[6]=t,t=e[5],e[5]=e[7],e[7]=t,this}getNormalMatrix(t){return this.setFromMatrix4(t).invert().transpose()}transposeIntoArray(t){let e=this.elements;return t[0]=e[0],t[1]=e[3],t[2]=e[6],t[3]=e[1],t[4]=e[4],t[5]=e[7],t[6]=e[2],t[7]=e[5],t[8]=e[8],this}setUvTransform(t,e,n,r,s,a,l){let u=Math.cos(s),h=Math.sin(s);return this.set(n*u,n*h,-n*(u*a+h*l)+a+t,-r*h,r*u,-r*(-h*a+u*l)+l+e,0,0,1),this}scale(t,e){return this.premultiply(wu.makeScale(t,e)),this}rotate(t){return this.premultiply(wu.makeRotation(-t)),this}translate(t,e){return this.premultiply(wu.makeTranslation(t,e)),this}makeTranslation(t,e){return t.isVector2?this.set(1,0,t.x,0,1,t.y,0,0,1):this.set(1,0,t,0,1,e,0,0,1),this}makeRotation(t){let e=Math.cos(t),n=Math.sin(t);return this.set(e,-n,0,n,e,0,0,0,1),this}makeScale(t,e){return this.set(t,0,0,0,e,0,0,0,1),this}equals(t){let e=this.elements,n=t.elements;for(let r=0;r<9;r++)if(e[r]!==n[r])return!1;return!0}fromArray(t,e=0){for(let n=0;n<9;n++)this.elements[n]=t[n+e];return this}toArray(t=[],e=0){let n=this.elements;return t[e]=n[0],t[e+1]=n[1],t[e+2]=n[2],t[e+3]=n[3],t[e+4]=n[4],t[e+5]=n[5],t[e+6]=n[6],t[e+7]=n[7],t[e+8]=n[8],t}clone(){return new this.constructor().fromArray(this.elements)}},wu=new _e;function Af(i){for(let t=i.length-1;t>=0;--t)if(i[t]>=65535)return!0;return!1}function Ko(i){return document.createElementNS("http://www.w3.org/1999/xhtml",i)}function rg(){let i=Ko("canvas");return i.style.display="block",i}var Wp={};function Js(i){i in Wp||(Wp[i]=!0,console.warn(i))}function sg(i,t,e){return new Promise(function(n,r){function s(){switch(i.clientWaitSync(t,i.SYNC_FLUSH_COMMANDS_BIT,0)){case i.WAIT_FAILED:r();break;case i.TIMEOUT_EXPIRED:setTimeout(s,e);break;default:n()}}setTimeout(s,e)})}var Xp=new _e().set(.4123908,.3575843,.1804808,.212639,.7151687,.0721923,.0193308,.1191948,.9505322),qp=new _e().set(3.2409699,-1.5373832,-.4986108,-.9692436,1.8759675,.0415551,.0556301,-.203977,1.0569715);function S1(){let i={enabled:!0,workingColorSpace:cs,spaces:{},convert:function(r,s,a){return this.enabled===!1||s===a||!s||!a||(this.spaces[s].transfer===Fe&&(r.r=ar(r.r),r.g=ar(r.g),r.b=ar(r.b)),this.spaces[s].primaries!==this.spaces[a].primaries&&(r.applyMatrix3(this.spaces[s].toXYZ),r.applyMatrix3(this.spaces[a].fromXYZ)),this.spaces[a].transfer===Fe&&(r.r=js(r.r),r.g=js(r.g),r.b=js(r.b))),r},workingToColorSpace:function(r,s){return this.convert(r,this.workingColorSpace,s)},colorSpaceToWorking:function(r,s){return this.convert(r,s,this.workingColorSpace)},getPrimaries:function(r){return this.spaces[r].primaries},getTransfer:function(r){return r===ur?Zo:this.spaces[r].transfer},getToneMappingMode:function(r){return this.spaces[r].outputColorSpaceConfig.toneMappingMode||"standard"},getLuminanceCoefficients:function(r,s=this.workingColorSpace){return r.fromArray(this.spaces[s].luminanceCoefficients)},define:function(r){Object.assign(this.spaces,r)},_getMatrix:function(r,s,a){return r.copy(this.spaces[s].toXYZ).multiply(this.spaces[a].fromXYZ)},_getDrawingBufferColorSpace:function(r){return this.spaces[r].outputColorSpaceConfig.drawingBufferColorSpace},_getUnpackColorSpace:function(r=this.workingColorSpace){return this.spaces[r].workingColorSpaceConfig.unpackColorSpace},fromWorkingColorSpace:function(r,s){return Js("THREE.ColorManagement: .fromWorkingColorSpace() has been renamed to .workingToColorSpace()."),i.workingToColorSpace(r,s)},toWorkingColorSpace:function(r,s){return Js("THREE.ColorManagement: .toWorkingColorSpace() has been renamed to .colorSpaceToWorking()."),i.colorSpaceToWorking(r,s)}},t=[.64,.33,.3,.6,.15,.06],e=[.2126,.7152,.0722],n=[.3127,.329];return i.define({[cs]:{primaries:t,whitePoint:n,transfer:Zo,toXYZ:Xp,fromXYZ:qp,luminanceCoefficients:e,workingColorSpaceConfig:{unpackColorSpace:wn},outputColorSpaceConfig:{drawingBufferColorSpace:wn}},[wn]:{primaries:t,whitePoint:n,transfer:Fe,toXYZ:Xp,fromXYZ:qp,luminanceCoefficients:e,outputColorSpaceConfig:{drawingBufferColorSpace:wn}}}),i}var Ae=S1();function ar(i){return i<.04045?i*.0773993808:Math.pow(i*.9478672986+.0521327014,2.4)}function js(i){return i<.0031308?i*12.92:1.055*Math.pow(i,.41666)-.055}var Ns,Qc=class{static getDataURL(t,e="image/png"){if(/^data:/i.test(t.src)||typeof HTMLCanvasElement>"u")return t.src;let n;if(t instanceof HTMLCanvasElement)n=t;else{Ns===void 0&&(Ns=Ko("canvas")),Ns.width=t.width,Ns.height=t.height;let r=Ns.getContext("2d");t instanceof ImageData?r.putImageData(t,0,0):r.drawImage(t,0,0,t.width,t.height),n=Ns}return n.toDataURL(e)}static sRGBToLinear(t){if(typeof HTMLImageElement<"u"&&t instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&t instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&t instanceof ImageBitmap){let e=Ko("canvas");e.width=t.width,e.height=t.height;let n=e.getContext("2d");n.drawImage(t,0,0,t.width,t.height);let r=n.getImageData(0,0,t.width,t.height),s=r.data;for(let a=0;a<s.length;a++)s[a]=ar(s[a]/255)*255;return n.putImageData(r,0,0),e}else if(t.data){let e=t.data.slice(0);for(let n=0;n<e.length;n++)e instanceof Uint8Array||e instanceof Uint8ClampedArray?e[n]=Math.floor(ar(e[n]/255)*255):e[n]=ar(e[n]);return{data:e,width:t.width,height:t.height}}else return console.warn("THREE.ImageUtils.sRGBToLinear(): Unsupported image type. No color space conversion applied."),t}},M1=0,Ks=class{constructor(t=null){this.isSource=!0,Object.defineProperty(this,"id",{value:M1++}),this.uuid=Aa(),this.data=t,this.dataReady=!0,this.version=0}getSize(t){let e=this.data;return typeof HTMLVideoElement<"u"&&e instanceof HTMLVideoElement?t.set(e.videoWidth,e.videoHeight,0):e instanceof VideoFrame?t.set(e.displayHeight,e.displayWidth,0):e!==null?t.set(e.width,e.height,e.depth||0):t.set(0,0,0),t}set needsUpdate(t){t===!0&&this.version++}toJSON(t){let e=t===void 0||typeof t=="string";if(!e&&t.images[this.uuid]!==void 0)return t.images[this.uuid];let n={uuid:this.uuid,url:""},r=this.data;if(r!==null){let s;if(Array.isArray(r)){s=[];for(let a=0,l=r.length;a<l;a++)r[a].isDataTexture?s.push(Eu(r[a].image)):s.push(Eu(r[a]))}else s=Eu(r);n.url=s}return e||(t.images[this.uuid]=n),n}};function Eu(i){return typeof HTMLImageElement<"u"&&i instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&i instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&i instanceof ImageBitmap?Qc.getDataURL(i):i.data?{data:Array.from(i.data),width:i.width,height:i.height,type:i.data.constructor.name}:(console.warn("THREE.Texture: Unable to serialize Texture."),{})}var w1=0,Tu=new K,An=class i extends cr{constructor(t=i.DEFAULT_IMAGE,e=i.DEFAULT_MAPPING,n=wr,r=wr,s=Tn,a=oi,l=xn,u=Ci,h=i.DEFAULT_ANISOTROPY,d=ur){super(),this.isTexture=!0,Object.defineProperty(this,"id",{value:w1++}),this.uuid=Aa(),this.name="",this.source=new Ks(t),this.mipmaps=[],this.mapping=e,this.channel=0,this.wrapS=n,this.wrapT=r,this.magFilter=s,this.minFilter=a,this.anisotropy=h,this.format=l,this.internalFormat=null,this.type=u,this.offset=new me(0,0),this.repeat=new me(1,1),this.center=new me(0,0),this.rotation=0,this.matrixAutoUpdate=!0,this.matrix=new _e,this.generateMipmaps=!0,this.premultiplyAlpha=!1,this.flipY=!0,this.unpackAlignment=4,this.colorSpace=d,this.userData={},this.updateRanges=[],this.version=0,this.onUpdate=null,this.renderTarget=null,this.isRenderTargetTexture=!1,this.isArrayTexture=!!(t&&t.depth&&t.depth>1),this.pmremVersion=0}get width(){return this.source.getSize(Tu).x}get height(){return this.source.getSize(Tu).y}get depth(){return this.source.getSize(Tu).z}get image(){return this.source.data}set image(t=null){this.source.data=t}updateMatrix(){this.matrix.setUvTransform(this.offset.x,this.offset.y,this.repeat.x,this.repeat.y,this.rotation,this.center.x,this.center.y)}addUpdateRange(t,e){this.updateRanges.push({start:t,count:e})}clearUpdateRanges(){this.updateRanges.length=0}clone(){return new this.constructor().copy(this)}copy(t){return this.name=t.name,this.source=t.source,this.mipmaps=t.mipmaps.slice(0),this.mapping=t.mapping,this.channel=t.channel,this.wrapS=t.wrapS,this.wrapT=t.wrapT,this.magFilter=t.magFilter,this.minFilter=t.minFilter,this.anisotropy=t.anisotropy,this.format=t.format,this.internalFormat=t.internalFormat,this.type=t.type,this.offset.copy(t.offset),this.repeat.copy(t.repeat),this.center.copy(t.center),this.rotation=t.rotation,this.matrixAutoUpdate=t.matrixAutoUpdate,this.matrix.copy(t.matrix),this.generateMipmaps=t.generateMipmaps,this.premultiplyAlpha=t.premultiplyAlpha,this.flipY=t.flipY,this.unpackAlignment=t.unpackAlignment,this.colorSpace=t.colorSpace,this.renderTarget=t.renderTarget,this.isRenderTargetTexture=t.isRenderTargetTexture,this.isArrayTexture=t.isArrayTexture,this.userData=JSON.parse(JSON.stringify(t.userData)),this.needsUpdate=!0,this}setValues(t){for(let e in t){let n=t[e];if(n===void 0){console.warn(`THREE.Texture.setValues(): parameter '${e}' has value of undefined.`);continue}let r=this[e];if(r===void 0){console.warn(`THREE.Texture.setValues(): property '${e}' does not exist.`);continue}r&&n&&r.isVector2&&n.isVector2||r&&n&&r.isVector3&&n.isVector3||r&&n&&r.isMatrix3&&n.isMatrix3?r.copy(n):this[e]=n}}toJSON(t){let e=t===void 0||typeof t=="string";if(!e&&t.textures[this.uuid]!==void 0)return t.textures[this.uuid];let n={metadata:{version:4.7,type:"Texture",generator:"Texture.toJSON"},uuid:this.uuid,name:this.name,image:this.source.toJSON(t).uuid,mapping:this.mapping,channel:this.channel,repeat:[this.repeat.x,this.repeat.y],offset:[this.offset.x,this.offset.y],center:[this.center.x,this.center.y],rotation:this.rotation,wrap:[this.wrapS,this.wrapT],format:this.format,internalFormat:this.internalFormat,type:this.type,colorSpace:this.colorSpace,minFilter:this.minFilter,magFilter:this.magFilter,anisotropy:this.anisotropy,flipY:this.flipY,generateMipmaps:this.generateMipmaps,premultiplyAlpha:this.premultiplyAlpha,unpackAlignment:this.unpackAlignment};return Object.keys(this.userData).length>0&&(n.userData=this.userData),e||(t.textures[this.uuid]=n),n}dispose(){this.dispatchEvent({type:"dispose"})}transformUv(t){if(this.mapping!==_f)return t;if(t.applyMatrix3(this.matrix),t.x<0||t.x>1)switch(this.wrapS){case Tr:t.x=t.x-Math.floor(t.x);break;case wr:t.x=t.x<0?0:1;break;case Zc:Math.abs(Math.floor(t.x)%2)===1?t.x=Math.ceil(t.x)-t.x:t.x=t.x-Math.floor(t.x);break}if(t.y<0||t.y>1)switch(this.wrapT){case Tr:t.y=t.y-Math.floor(t.y);break;case wr:t.y=t.y<0?0:1;break;case Zc:Math.abs(Math.floor(t.y)%2)===1?t.y=Math.ceil(t.y)-t.y:t.y=t.y-Math.floor(t.y);break}return this.flipY&&(t.y=1-t.y),t}set needsUpdate(t){t===!0&&(this.version++,this.source.needsUpdate=!0)}set needsPMREMUpdate(t){t===!0&&this.pmremVersion++}};An.DEFAULT_IMAGE=null;An.DEFAULT_MAPPING=_f;An.DEFAULT_ANISOTROPY=1;var De=class i{constructor(t=0,e=0,n=0,r=1){i.prototype.isVector4=!0,this.x=t,this.y=e,this.z=n,this.w=r}get width(){return this.z}set width(t){this.z=t}get height(){return this.w}set height(t){this.w=t}set(t,e,n,r){return this.x=t,this.y=e,this.z=n,this.w=r,this}setScalar(t){return this.x=t,this.y=t,this.z=t,this.w=t,this}setX(t){return this.x=t,this}setY(t){return this.y=t,this}setZ(t){return this.z=t,this}setW(t){return this.w=t,this}setComponent(t,e){switch(t){case 0:this.x=e;break;case 1:this.y=e;break;case 2:this.z=e;break;case 3:this.w=e;break;default:throw new Error("index is out of range: "+t)}return this}getComponent(t){switch(t){case 0:return this.x;case 1:return this.y;case 2:return this.z;case 3:return this.w;default:throw new Error("index is out of range: "+t)}}clone(){return new this.constructor(this.x,this.y,this.z,this.w)}copy(t){return this.x=t.x,this.y=t.y,this.z=t.z,this.w=t.w!==void 0?t.w:1,this}add(t){return this.x+=t.x,this.y+=t.y,this.z+=t.z,this.w+=t.w,this}addScalar(t){return this.x+=t,this.y+=t,this.z+=t,this.w+=t,this}addVectors(t,e){return this.x=t.x+e.x,this.y=t.y+e.y,this.z=t.z+e.z,this.w=t.w+e.w,this}addScaledVector(t,e){return this.x+=t.x*e,this.y+=t.y*e,this.z+=t.z*e,this.w+=t.w*e,this}sub(t){return this.x-=t.x,this.y-=t.y,this.z-=t.z,this.w-=t.w,this}subScalar(t){return this.x-=t,this.y-=t,this.z-=t,this.w-=t,this}subVectors(t,e){return this.x=t.x-e.x,this.y=t.y-e.y,this.z=t.z-e.z,this.w=t.w-e.w,this}multiply(t){return this.x*=t.x,this.y*=t.y,this.z*=t.z,this.w*=t.w,this}multiplyScalar(t){return this.x*=t,this.y*=t,this.z*=t,this.w*=t,this}applyMatrix4(t){let e=this.x,n=this.y,r=this.z,s=this.w,a=t.elements;return this.x=a[0]*e+a[4]*n+a[8]*r+a[12]*s,this.y=a[1]*e+a[5]*n+a[9]*r+a[13]*s,this.z=a[2]*e+a[6]*n+a[10]*r+a[14]*s,this.w=a[3]*e+a[7]*n+a[11]*r+a[15]*s,this}divide(t){return this.x/=t.x,this.y/=t.y,this.z/=t.z,this.w/=t.w,this}divideScalar(t){return this.multiplyScalar(1/t)}setAxisAngleFromQuaternion(t){this.w=2*Math.acos(t.w);let e=Math.sqrt(1-t.w*t.w);return e<1e-4?(this.x=1,this.y=0,this.z=0):(this.x=t.x/e,this.y=t.y/e,this.z=t.z/e),this}setAxisAngleFromRotationMatrix(t){let e,n,r,s,u=t.elements,h=u[0],d=u[4],f=u[8],p=u[1],g=u[5],x=u[9],b=u[2],y=u[6],_=u[10];if(Math.abs(d-p)<.01&&Math.abs(f-b)<.01&&Math.abs(x-y)<.01){if(Math.abs(d+p)<.1&&Math.abs(f+b)<.1&&Math.abs(x+y)<.1&&Math.abs(h+g+_-3)<.1)return this.set(1,0,0,0),this;e=Math.PI;let E=(h+1)/2,S=(g+1)/2,A=(_+1)/2,C=(d+p)/4,L=(f+b)/4,I=(x+y)/4;return E>S&&E>A?E<.01?(n=0,r=.707106781,s=.707106781):(n=Math.sqrt(E),r=C/n,s=L/n):S>A?S<.01?(n=.707106781,r=0,s=.707106781):(r=Math.sqrt(S),n=C/r,s=I/r):A<.01?(n=.707106781,r=.707106781,s=0):(s=Math.sqrt(A),n=L/s,r=I/s),this.set(n,r,s,e),this}let w=Math.sqrt((y-x)*(y-x)+(f-b)*(f-b)+(p-d)*(p-d));return Math.abs(w)<.001&&(w=1),this.x=(y-x)/w,this.y=(f-b)/w,this.z=(p-d)/w,this.w=Math.acos((h+g+_-1)/2),this}setFromMatrixPosition(t){let e=t.elements;return this.x=e[12],this.y=e[13],this.z=e[14],this.w=e[15],this}min(t){return this.x=Math.min(this.x,t.x),this.y=Math.min(this.y,t.y),this.z=Math.min(this.z,t.z),this.w=Math.min(this.w,t.w),this}max(t){return this.x=Math.max(this.x,t.x),this.y=Math.max(this.y,t.y),this.z=Math.max(this.z,t.z),this.w=Math.max(this.w,t.w),this}clamp(t,e){return this.x=Ee(this.x,t.x,e.x),this.y=Ee(this.y,t.y,e.y),this.z=Ee(this.z,t.z,e.z),this.w=Ee(this.w,t.w,e.w),this}clampScalar(t,e){return this.x=Ee(this.x,t,e),this.y=Ee(this.y,t,e),this.z=Ee(this.z,t,e),this.w=Ee(this.w,t,e),this}clampLength(t,e){let n=this.length();return this.divideScalar(n||1).multiplyScalar(Ee(n,t,e))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this.w=Math.floor(this.w),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this.w=Math.ceil(this.w),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this.w=Math.round(this.w),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this.w=Math.trunc(this.w),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this.w=-this.w,this}dot(t){return this.x*t.x+this.y*t.y+this.z*t.z+this.w*t.w}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)+Math.abs(this.w)}normalize(){return this.divideScalar(this.length()||1)}setLength(t){return this.normalize().multiplyScalar(t)}lerp(t,e){return this.x+=(t.x-this.x)*e,this.y+=(t.y-this.y)*e,this.z+=(t.z-this.z)*e,this.w+=(t.w-this.w)*e,this}lerpVectors(t,e,n){return this.x=t.x+(e.x-t.x)*n,this.y=t.y+(e.y-t.y)*n,this.z=t.z+(e.z-t.z)*n,this.w=t.w+(e.w-t.w)*n,this}equals(t){return t.x===this.x&&t.y===this.y&&t.z===this.z&&t.w===this.w}fromArray(t,e=0){return this.x=t[e],this.y=t[e+1],this.z=t[e+2],this.w=t[e+3],this}toArray(t=[],e=0){return t[e]=this.x,t[e+1]=this.y,t[e+2]=this.z,t[e+3]=this.w,t}fromBufferAttribute(t,e){return this.x=t.getX(e),this.y=t.getY(e),this.z=t.getZ(e),this.w=t.getW(e),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this.w=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z,yield this.w}},tl=class extends cr{constructor(t=1,e=1,n={}){super(),n=Object.assign({generateMipmaps:!1,internalFormat:null,minFilter:Tn,depthBuffer:!0,stencilBuffer:!1,resolveDepthBuffer:!0,resolveStencilBuffer:!0,depthTexture:null,samples:0,count:1,depth:1,multiview:!1},n),this.isRenderTarget=!0,this.width=t,this.height=e,this.depth=n.depth,this.scissor=new De(0,0,t,e),this.scissorTest=!1,this.viewport=new De(0,0,t,e);let r={width:t,height:e,depth:n.depth},s=new An(r);this.textures=[];let a=n.count;for(let l=0;l<a;l++)this.textures[l]=s.clone(),this.textures[l].isRenderTargetTexture=!0,this.textures[l].renderTarget=this;this._setTextureOptions(n),this.depthBuffer=n.depthBuffer,this.stencilBuffer=n.stencilBuffer,this.resolveDepthBuffer=n.resolveDepthBuffer,this.resolveStencilBuffer=n.resolveStencilBuffer,this._depthTexture=null,this.depthTexture=n.depthTexture,this.samples=n.samples,this.multiview=n.multiview}_setTextureOptions(t={}){let e={minFilter:Tn,generateMipmaps:!1,flipY:!1,internalFormat:null};t.mapping!==void 0&&(e.mapping=t.mapping),t.wrapS!==void 0&&(e.wrapS=t.wrapS),t.wrapT!==void 0&&(e.wrapT=t.wrapT),t.wrapR!==void 0&&(e.wrapR=t.wrapR),t.magFilter!==void 0&&(e.magFilter=t.magFilter),t.minFilter!==void 0&&(e.minFilter=t.minFilter),t.format!==void 0&&(e.format=t.format),t.type!==void 0&&(e.type=t.type),t.anisotropy!==void 0&&(e.anisotropy=t.anisotropy),t.colorSpace!==void 0&&(e.colorSpace=t.colorSpace),t.flipY!==void 0&&(e.flipY=t.flipY),t.generateMipmaps!==void 0&&(e.generateMipmaps=t.generateMipmaps),t.internalFormat!==void 0&&(e.internalFormat=t.internalFormat);for(let n=0;n<this.textures.length;n++)this.textures[n].setValues(e)}get texture(){return this.textures[0]}set texture(t){this.textures[0]=t}set depthTexture(t){this._depthTexture!==null&&(this._depthTexture.renderTarget=null),t!==null&&(t.renderTarget=this),this._depthTexture=t}get depthTexture(){return this._depthTexture}setSize(t,e,n=1){if(this.width!==t||this.height!==e||this.depth!==n){this.width=t,this.height=e,this.depth=n;for(let r=0,s=this.textures.length;r<s;r++)this.textures[r].image.width=t,this.textures[r].image.height=e,this.textures[r].image.depth=n,this.textures[r].isArrayTexture=this.textures[r].image.depth>1;this.dispose()}this.viewport.set(0,0,t,e),this.scissor.set(0,0,t,e)}clone(){return new this.constructor().copy(this)}copy(t){this.width=t.width,this.height=t.height,this.depth=t.depth,this.scissor.copy(t.scissor),this.scissorTest=t.scissorTest,this.viewport.copy(t.viewport),this.textures.length=0;for(let e=0,n=t.textures.length;e<n;e++){this.textures[e]=t.textures[e].clone(),this.textures[e].isRenderTargetTexture=!0,this.textures[e].renderTarget=this;let r=Object.assign({},t.textures[e].image);this.textures[e].source=new Ks(r)}return this.depthBuffer=t.depthBuffer,this.stencilBuffer=t.stencilBuffer,this.resolveDepthBuffer=t.resolveDepthBuffer,this.resolveStencilBuffer=t.resolveStencilBuffer,t.depthTexture!==null&&(this.depthTexture=t.depthTexture.clone()),this.samples=t.samples,this}dispose(){this.dispatchEvent({type:"dispose"})}},Wi=class extends tl{constructor(t=1,e=1,n={}){super(t,e,n),this.isWebGLRenderTarget=!0}},Qo=class extends An{constructor(t=null,e=1,n=1,r=1){super(null),this.isDataArrayTexture=!0,this.image={data:t,width:e,height:n,depth:r},this.magFilter=Un,this.minFilter=Un,this.wrapR=wr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1,this.layerUpdates=new Set}addLayerUpdate(t){this.layerUpdates.add(t)}clearLayerUpdates(){this.layerUpdates.clear()}};var el=class extends An{constructor(t=null,e=1,n=1,r=1){super(null),this.isData3DTexture=!0,this.image={data:t,width:e,height:n,depth:r},this.magFilter=Un,this.minFilter=Un,this.wrapR=wr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var Xi=class{constructor(t=new K(1/0,1/0,1/0),e=new K(-1/0,-1/0,-1/0)){this.isBox3=!0,this.min=t,this.max=e}set(t,e){return this.min.copy(t),this.max.copy(e),this}setFromArray(t){this.makeEmpty();for(let e=0,n=t.length;e<n;e+=3)this.expandByPoint(vi.fromArray(t,e));return this}setFromBufferAttribute(t){this.makeEmpty();for(let e=0,n=t.count;e<n;e++)this.expandByPoint(vi.fromBufferAttribute(t,e));return this}setFromPoints(t){this.makeEmpty();for(let e=0,n=t.length;e<n;e++)this.expandByPoint(t[e]);return this}setFromCenterAndSize(t,e){let n=vi.copy(e).multiplyScalar(.5);return this.min.copy(t).sub(n),this.max.copy(t).add(n),this}setFromObject(t,e=!1){return this.makeEmpty(),this.expandByObject(t,e)}clone(){return new this.constructor().copy(this)}copy(t){return this.min.copy(t.min),this.max.copy(t.max),this}makeEmpty(){return this.min.x=this.min.y=this.min.z=1/0,this.max.x=this.max.y=this.max.z=-1/0,this}isEmpty(){return this.max.x<this.min.x||this.max.y<this.min.y||this.max.z<this.min.z}getCenter(t){return this.isEmpty()?t.set(0,0,0):t.addVectors(this.min,this.max).multiplyScalar(.5)}getSize(t){return this.isEmpty()?t.set(0,0,0):t.subVectors(this.max,this.min)}expandByPoint(t){return this.min.min(t),this.max.max(t),this}expandByVector(t){return this.min.sub(t),this.max.add(t),this}expandByScalar(t){return this.min.addScalar(-t),this.max.addScalar(t),this}expandByObject(t,e=!1){t.updateWorldMatrix(!1,!1);let n=t.geometry;if(n!==void 0){let s=n.getAttribute("position");if(e===!0&&s!==void 0&&t.isInstancedMesh!==!0)for(let a=0,l=s.count;a<l;a++)t.isMesh===!0?t.getVertexPosition(a,vi):vi.fromBufferAttribute(s,a),vi.applyMatrix4(t.matrixWorld),this.expandByPoint(vi);else t.boundingBox!==void 0?(t.boundingBox===null&&t.computeBoundingBox(),wc.copy(t.boundingBox)):(n.boundingBox===null&&n.computeBoundingBox(),wc.copy(n.boundingBox)),wc.applyMatrix4(t.matrixWorld),this.union(wc)}let r=t.children;for(let s=0,a=r.length;s<a;s++)this.expandByObject(r[s],e);return this}containsPoint(t){return t.x>=this.min.x&&t.x<=this.max.x&&t.y>=this.min.y&&t.y<=this.max.y&&t.z>=this.min.z&&t.z<=this.max.z}containsBox(t){return this.min.x<=t.min.x&&t.max.x<=this.max.x&&this.min.y<=t.min.y&&t.max.y<=this.max.y&&this.min.z<=t.min.z&&t.max.z<=this.max.z}getParameter(t,e){return e.set((t.x-this.min.x)/(this.max.x-this.min.x),(t.y-this.min.y)/(this.max.y-this.min.y),(t.z-this.min.z)/(this.max.z-this.min.z))}intersectsBox(t){return t.max.x>=this.min.x&&t.min.x<=this.max.x&&t.max.y>=this.min.y&&t.min.y<=this.max.y&&t.max.z>=this.min.z&&t.min.z<=this.max.z}intersectsSphere(t){return this.clampPoint(t.center,vi),vi.distanceToSquared(t.center)<=t.radius*t.radius}intersectsPlane(t){let e,n;return t.normal.x>0?(e=t.normal.x*this.min.x,n=t.normal.x*this.max.x):(e=t.normal.x*this.max.x,n=t.normal.x*this.min.x),t.normal.y>0?(e+=t.normal.y*this.min.y,n+=t.normal.y*this.max.y):(e+=t.normal.y*this.max.y,n+=t.normal.y*this.min.y),t.normal.z>0?(e+=t.normal.z*this.min.z,n+=t.normal.z*this.max.z):(e+=t.normal.z*this.max.z,n+=t.normal.z*this.min.z),e<=-t.constant&&n>=-t.constant}intersectsTriangle(t){if(this.isEmpty())return!1;this.getCenter(Vo),Ec.subVectors(this.max,Vo),Os.subVectors(t.a,Vo),ks.subVectors(t.b,Vo),Bs.subVectors(t.c,Vo),_r.subVectors(ks,Os),vr.subVectors(Bs,ks),es.subVectors(Os,Bs);let e=[0,-_r.z,_r.y,0,-vr.z,vr.y,0,-es.z,es.y,_r.z,0,-_r.x,vr.z,0,-vr.x,es.z,0,-es.x,-_r.y,_r.x,0,-vr.y,vr.x,0,-es.y,es.x,0];return!Au(e,Os,ks,Bs,Ec)||(e=[1,0,0,0,1,0,0,0,1],!Au(e,Os,ks,Bs,Ec))?!1:(Tc.crossVectors(_r,vr),e=[Tc.x,Tc.y,Tc.z],Au(e,Os,ks,Bs,Ec))}clampPoint(t,e){return e.copy(t).clamp(this.min,this.max)}distanceToPoint(t){return this.clampPoint(t,vi).distanceTo(t)}getBoundingSphere(t){return this.isEmpty()?t.makeEmpty():(this.getCenter(t.center),t.radius=this.getSize(vi).length()*.5),t}intersect(t){return this.min.max(t.min),this.max.min(t.max),this.isEmpty()&&this.makeEmpty(),this}union(t){return this.min.min(t.min),this.max.max(t.max),this}applyMatrix4(t){return this.isEmpty()?this:(nr[0].set(this.min.x,this.min.y,this.min.z).applyMatrix4(t),nr[1].set(this.min.x,this.min.y,this.max.z).applyMatrix4(t),nr[2].set(this.min.x,this.max.y,this.min.z).applyMatrix4(t),nr[3].set(this.min.x,this.max.y,this.max.z).applyMatrix4(t),nr[4].set(this.max.x,this.min.y,this.min.z).applyMatrix4(t),nr[5].set(this.max.x,this.min.y,this.max.z).applyMatrix4(t),nr[6].set(this.max.x,this.max.y,this.min.z).applyMatrix4(t),nr[7].set(this.max.x,this.max.y,this.max.z).applyMatrix4(t),this.setFromPoints(nr),this)}translate(t){return this.min.add(t),this.max.add(t),this}equals(t){return t.min.equals(this.min)&&t.max.equals(this.max)}toJSON(){return{min:this.min.toArray(),max:this.max.toArray()}}fromJSON(t){return this.min.fromArray(t.min),this.max.fromArray(t.max),this}},nr=[new K,new K,new K,new K,new K,new K,new K,new K],vi=new K,wc=new Xi,Os=new K,ks=new K,Bs=new K,_r=new K,vr=new K,es=new K,Vo=new K,Ec=new K,Tc=new K,ns=new K;function Au(i,t,e,n,r){for(let s=0,a=i.length-3;s<=a;s+=3){ns.fromArray(i,s);let l=r.x*Math.abs(ns.x)+r.y*Math.abs(ns.y)+r.z*Math.abs(ns.z),u=t.dot(ns),h=e.dot(ns),d=n.dot(ns);if(Math.max(-Math.max(u,h,d),Math.min(u,h,d))>l)return!1}return!0}var E1=new Xi,Ho=new K,Cu=new K,qi=class{constructor(t=new K,e=-1){this.isSphere=!0,this.center=t,this.radius=e}set(t,e){return this.center.copy(t),this.radius=e,this}setFromPoints(t,e){let n=this.center;e!==void 0?n.copy(e):E1.setFromPoints(t).getCenter(n);let r=0;for(let s=0,a=t.length;s<a;s++)r=Math.max(r,n.distanceToSquared(t[s]));return this.radius=Math.sqrt(r),this}copy(t){return this.center.copy(t.center),this.radius=t.radius,this}isEmpty(){return this.radius<0}makeEmpty(){return this.center.set(0,0,0),this.radius=-1,this}containsPoint(t){return t.distanceToSquared(this.center)<=this.radius*this.radius}distanceToPoint(t){return t.distanceTo(this.center)-this.radius}intersectsSphere(t){let e=this.radius+t.radius;return t.center.distanceToSquared(this.center)<=e*e}intersectsBox(t){return t.intersectsSphere(this)}intersectsPlane(t){return Math.abs(t.distanceToPoint(this.center))<=this.radius}clampPoint(t,e){let n=this.center.distanceToSquared(t);return e.copy(t),n>this.radius*this.radius&&(e.sub(this.center).normalize(),e.multiplyScalar(this.radius).add(this.center)),e}getBoundingBox(t){return this.isEmpty()?(t.makeEmpty(),t):(t.set(this.center,this.center),t.expandByScalar(this.radius),t)}applyMatrix4(t){return this.center.applyMatrix4(t),this.radius=this.radius*t.getMaxScaleOnAxis(),this}translate(t){return this.center.add(t),this}expandByPoint(t){if(this.isEmpty())return this.center.copy(t),this.radius=0,this;Ho.subVectors(t,this.center);let e=Ho.lengthSq();if(e>this.radius*this.radius){let n=Math.sqrt(e),r=(n-this.radius)*.5;this.center.addScaledVector(Ho,r/n),this.radius+=r}return this}union(t){return t.isEmpty()?this:this.isEmpty()?(this.copy(t),this):(this.center.equals(t.center)===!0?this.radius=Math.max(this.radius,t.radius):(Cu.subVectors(t.center,this.center).setLength(t.radius),this.expandByPoint(Ho.copy(t.center).add(Cu)),this.expandByPoint(Ho.copy(t.center).sub(Cu))),this)}equals(t){return t.center.equals(this.center)&&t.radius===this.radius}clone(){return new this.constructor().copy(this)}toJSON(){return{radius:this.radius,center:this.center.toArray()}}fromJSON(t){return this.radius=t.radius,this.center.fromArray(t.center),this}},ir=new K,Ru=new K,Ac=new K,yr=new K,Pu=new K,Cc=new K,Iu=new K,Qs=class{constructor(t=new K,e=new K(0,0,-1)){this.origin=t,this.direction=e}set(t,e){return this.origin.copy(t),this.direction.copy(e),this}copy(t){return this.origin.copy(t.origin),this.direction.copy(t.direction),this}at(t,e){return e.copy(this.origin).addScaledVector(this.direction,t)}lookAt(t){return this.direction.copy(t).sub(this.origin).normalize(),this}recast(t){return this.origin.copy(this.at(t,ir)),this}closestPointToPoint(t,e){e.subVectors(t,this.origin);let n=e.dot(this.direction);return n<0?e.copy(this.origin):e.copy(this.origin).addScaledVector(this.direction,n)}distanceToPoint(t){return Math.sqrt(this.distanceSqToPoint(t))}distanceSqToPoint(t){let e=ir.subVectors(t,this.origin).dot(this.direction);return e<0?this.origin.distanceToSquared(t):(ir.copy(this.origin).addScaledVector(this.direction,e),ir.distanceToSquared(t))}distanceSqToSegment(t,e,n,r){Ru.copy(t).add(e).multiplyScalar(.5),Ac.copy(e).sub(t).normalize(),yr.copy(this.origin).sub(Ru);let s=t.distanceTo(e)*.5,a=-this.direction.dot(Ac),l=yr.dot(this.direction),u=-yr.dot(Ac),h=yr.lengthSq(),d=Math.abs(1-a*a),f,p,g,x;if(d>0)if(f=a*u-l,p=a*l-u,x=s*d,f>=0)if(p>=-x)if(p<=x){let b=1/d;f*=b,p*=b,g=f*(f+a*p+2*l)+p*(a*f+p+2*u)+h}else p=s,f=Math.max(0,-(a*p+l)),g=-f*f+p*(p+2*u)+h;else p=-s,f=Math.max(0,-(a*p+l)),g=-f*f+p*(p+2*u)+h;else p<=-x?(f=Math.max(0,-(-a*s+l)),p=f>0?-s:Math.min(Math.max(-s,-u),s),g=-f*f+p*(p+2*u)+h):p<=x?(f=0,p=Math.min(Math.max(-s,-u),s),g=p*(p+2*u)+h):(f=Math.max(0,-(a*s+l)),p=f>0?s:Math.min(Math.max(-s,-u),s),g=-f*f+p*(p+2*u)+h);else p=a>0?-s:s,f=Math.max(0,-(a*p+l)),g=-f*f+p*(p+2*u)+h;return n&&n.copy(this.origin).addScaledVector(this.direction,f),r&&r.copy(Ru).addScaledVector(Ac,p),g}intersectSphere(t,e){ir.subVectors(t.center,this.origin);let n=ir.dot(this.direction),r=ir.dot(ir)-n*n,s=t.radius*t.radius;if(r>s)return null;let a=Math.sqrt(s-r),l=n-a,u=n+a;return u<0?null:l<0?this.at(u,e):this.at(l,e)}intersectsSphere(t){return t.radius<0?!1:this.distanceSqToPoint(t.center)<=t.radius*t.radius}distanceToPlane(t){let e=t.normal.dot(this.direction);if(e===0)return t.distanceToPoint(this.origin)===0?0:null;let n=-(this.origin.dot(t.normal)+t.constant)/e;return n>=0?n:null}intersectPlane(t,e){let n=this.distanceToPlane(t);return n===null?null:this.at(n,e)}intersectsPlane(t){let e=t.distanceToPoint(this.origin);return e===0||t.normal.dot(this.direction)*e<0}intersectBox(t,e){let n,r,s,a,l,u,h=1/this.direction.x,d=1/this.direction.y,f=1/this.direction.z,p=this.origin;return h>=0?(n=(t.min.x-p.x)*h,r=(t.max.x-p.x)*h):(n=(t.max.x-p.x)*h,r=(t.min.x-p.x)*h),d>=0?(s=(t.min.y-p.y)*d,a=(t.max.y-p.y)*d):(s=(t.max.y-p.y)*d,a=(t.min.y-p.y)*d),n>a||s>r||((s>n||isNaN(n))&&(n=s),(a<r||isNaN(r))&&(r=a),f>=0?(l=(t.min.z-p.z)*f,u=(t.max.z-p.z)*f):(l=(t.max.z-p.z)*f,u=(t.min.z-p.z)*f),n>u||l>r)||((l>n||n!==n)&&(n=l),(u<r||r!==r)&&(r=u),r<0)?null:this.at(n>=0?n:r,e)}intersectsBox(t){return this.intersectBox(t,ir)!==null}intersectTriangle(t,e,n,r,s){Pu.subVectors(e,t),Cc.subVectors(n,t),Iu.crossVectors(Pu,Cc);let a=this.direction.dot(Iu),l;if(a>0){if(r)return null;l=1}else if(a<0)l=-1,a=-a;else return null;yr.subVectors(this.origin,t);let u=l*this.direction.dot(Cc.crossVectors(yr,Cc));if(u<0)return null;let h=l*this.direction.dot(Pu.cross(yr));if(h<0||u+h>a)return null;let d=-l*yr.dot(Iu);return d<0?null:this.at(d/a,s)}applyMatrix4(t){return this.origin.applyMatrix4(t),this.direction.transformDirection(t),this}equals(t){return t.origin.equals(this.origin)&&t.direction.equals(this.direction)}clone(){return new this.constructor().copy(this)}},Le=class i{constructor(t,e,n,r,s,a,l,u,h,d,f,p,g,x,b,y){i.prototype.isMatrix4=!0,this.elements=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],t!==void 0&&this.set(t,e,n,r,s,a,l,u,h,d,f,p,g,x,b,y)}set(t,e,n,r,s,a,l,u,h,d,f,p,g,x,b,y){let _=this.elements;return _[0]=t,_[4]=e,_[8]=n,_[12]=r,_[1]=s,_[5]=a,_[9]=l,_[13]=u,_[2]=h,_[6]=d,_[10]=f,_[14]=p,_[3]=g,_[7]=x,_[11]=b,_[15]=y,this}identity(){return this.set(1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1),this}clone(){return new i().fromArray(this.elements)}copy(t){let e=this.elements,n=t.elements;return e[0]=n[0],e[1]=n[1],e[2]=n[2],e[3]=n[3],e[4]=n[4],e[5]=n[5],e[6]=n[6],e[7]=n[7],e[8]=n[8],e[9]=n[9],e[10]=n[10],e[11]=n[11],e[12]=n[12],e[13]=n[13],e[14]=n[14],e[15]=n[15],this}copyPosition(t){let e=this.elements,n=t.elements;return e[12]=n[12],e[13]=n[13],e[14]=n[14],this}setFromMatrix3(t){let e=t.elements;return this.set(e[0],e[3],e[6],0,e[1],e[4],e[7],0,e[2],e[5],e[8],0,0,0,0,1),this}extractBasis(t,e,n){return t.setFromMatrixColumn(this,0),e.setFromMatrixColumn(this,1),n.setFromMatrixColumn(this,2),this}makeBasis(t,e,n){return this.set(t.x,e.x,n.x,0,t.y,e.y,n.y,0,t.z,e.z,n.z,0,0,0,0,1),this}extractRotation(t){let e=this.elements,n=t.elements,r=1/zs.setFromMatrixColumn(t,0).length(),s=1/zs.setFromMatrixColumn(t,1).length(),a=1/zs.setFromMatrixColumn(t,2).length();return e[0]=n[0]*r,e[1]=n[1]*r,e[2]=n[2]*r,e[3]=0,e[4]=n[4]*s,e[5]=n[5]*s,e[6]=n[6]*s,e[7]=0,e[8]=n[8]*a,e[9]=n[9]*a,e[10]=n[10]*a,e[11]=0,e[12]=0,e[13]=0,e[14]=0,e[15]=1,this}makeRotationFromEuler(t){let e=this.elements,n=t.x,r=t.y,s=t.z,a=Math.cos(n),l=Math.sin(n),u=Math.cos(r),h=Math.sin(r),d=Math.cos(s),f=Math.sin(s);if(t.order==="XYZ"){let p=a*d,g=a*f,x=l*d,b=l*f;e[0]=u*d,e[4]=-u*f,e[8]=h,e[1]=g+x*h,e[5]=p-b*h,e[9]=-l*u,e[2]=b-p*h,e[6]=x+g*h,e[10]=a*u}else if(t.order==="YXZ"){let p=u*d,g=u*f,x=h*d,b=h*f;e[0]=p+b*l,e[4]=x*l-g,e[8]=a*h,e[1]=a*f,e[5]=a*d,e[9]=-l,e[2]=g*l-x,e[6]=b+p*l,e[10]=a*u}else if(t.order==="ZXY"){let p=u*d,g=u*f,x=h*d,b=h*f;e[0]=p-b*l,e[4]=-a*f,e[8]=x+g*l,e[1]=g+x*l,e[5]=a*d,e[9]=b-p*l,e[2]=-a*h,e[6]=l,e[10]=a*u}else if(t.order==="ZYX"){let p=a*d,g=a*f,x=l*d,b=l*f;e[0]=u*d,e[4]=x*h-g,e[8]=p*h+b,e[1]=u*f,e[5]=b*h+p,e[9]=g*h-x,e[2]=-h,e[6]=l*u,e[10]=a*u}else if(t.order==="YZX"){let p=a*u,g=a*h,x=l*u,b=l*h;e[0]=u*d,e[4]=b-p*f,e[8]=x*f+g,e[1]=f,e[5]=a*d,e[9]=-l*d,e[2]=-h*d,e[6]=g*f+x,e[10]=p-b*f}else if(t.order==="XZY"){let p=a*u,g=a*h,x=l*u,b=l*h;e[0]=u*d,e[4]=-f,e[8]=h*d,e[1]=p*f+b,e[5]=a*d,e[9]=g*f-x,e[2]=x*f-g,e[6]=l*d,e[10]=b*f+p}return e[3]=0,e[7]=0,e[11]=0,e[12]=0,e[13]=0,e[14]=0,e[15]=1,this}makeRotationFromQuaternion(t){return this.compose(T1,t,A1)}lookAt(t,e,n){let r=this.elements;return qn.subVectors(t,e),qn.lengthSq()===0&&(qn.z=1),qn.normalize(),xr.crossVectors(n,qn),xr.lengthSq()===0&&(Math.abs(n.z)===1?qn.x+=1e-4:qn.z+=1e-4,qn.normalize(),xr.crossVectors(n,qn)),xr.normalize(),Rc.crossVectors(qn,xr),r[0]=xr.x,r[4]=Rc.x,r[8]=qn.x,r[1]=xr.y,r[5]=Rc.y,r[9]=qn.y,r[2]=xr.z,r[6]=Rc.z,r[10]=qn.z,this}multiply(t){return this.multiplyMatrices(this,t)}premultiply(t){return this.multiplyMatrices(t,this)}multiplyMatrices(t,e){let n=t.elements,r=e.elements,s=this.elements,a=n[0],l=n[4],u=n[8],h=n[12],d=n[1],f=n[5],p=n[9],g=n[13],x=n[2],b=n[6],y=n[10],_=n[14],w=n[3],E=n[7],S=n[11],A=n[15],C=r[0],L=r[4],I=r[8],R=r[12],P=r[1],B=r[5],U=r[9],G=r[13],W=r[2],$=r[6],q=r[10],Y=r[14],X=r[3],j=r[7],et=r[11],yt=r[15];return s[0]=a*C+l*P+u*W+h*X,s[4]=a*L+l*B+u*$+h*j,s[8]=a*I+l*U+u*q+h*et,s[12]=a*R+l*G+u*Y+h*yt,s[1]=d*C+f*P+p*W+g*X,s[5]=d*L+f*B+p*$+g*j,s[9]=d*I+f*U+p*q+g*et,s[13]=d*R+f*G+p*Y+g*yt,s[2]=x*C+b*P+y*W+_*X,s[6]=x*L+b*B+y*$+_*j,s[10]=x*I+b*U+y*q+_*et,s[14]=x*R+b*G+y*Y+_*yt,s[3]=w*C+E*P+S*W+A*X,s[7]=w*L+E*B+S*$+A*j,s[11]=w*I+E*U+S*q+A*et,s[15]=w*R+E*G+S*Y+A*yt,this}multiplyScalar(t){let e=this.elements;return e[0]*=t,e[4]*=t,e[8]*=t,e[12]*=t,e[1]*=t,e[5]*=t,e[9]*=t,e[13]*=t,e[2]*=t,e[6]*=t,e[10]*=t,e[14]*=t,e[3]*=t,e[7]*=t,e[11]*=t,e[15]*=t,this}determinant(){let t=this.elements,e=t[0],n=t[4],r=t[8],s=t[12],a=t[1],l=t[5],u=t[9],h=t[13],d=t[2],f=t[6],p=t[10],g=t[14],x=t[3],b=t[7],y=t[11],_=t[15];return x*(+s*u*f-r*h*f-s*l*p+n*h*p+r*l*g-n*u*g)+b*(+e*u*g-e*h*p+s*a*p-r*a*g+r*h*d-s*u*d)+y*(+e*h*f-e*l*g-s*a*f+n*a*g+s*l*d-n*h*d)+_*(-r*l*d-e*u*f+e*l*p+r*a*f-n*a*p+n*u*d)}transpose(){let t=this.elements,e;return e=t[1],t[1]=t[4],t[4]=e,e=t[2],t[2]=t[8],t[8]=e,e=t[6],t[6]=t[9],t[9]=e,e=t[3],t[3]=t[12],t[12]=e,e=t[7],t[7]=t[13],t[13]=e,e=t[11],t[11]=t[14],t[14]=e,this}setPosition(t,e,n){let r=this.elements;return t.isVector3?(r[12]=t.x,r[13]=t.y,r[14]=t.z):(r[12]=t,r[13]=e,r[14]=n),this}invert(){let t=this.elements,e=t[0],n=t[1],r=t[2],s=t[3],a=t[4],l=t[5],u=t[6],h=t[7],d=t[8],f=t[9],p=t[10],g=t[11],x=t[12],b=t[13],y=t[14],_=t[15],w=f*y*h-b*p*h+b*u*g-l*y*g-f*u*_+l*p*_,E=x*p*h-d*y*h-x*u*g+a*y*g+d*u*_-a*p*_,S=d*b*h-x*f*h+x*l*g-a*b*g-d*l*_+a*f*_,A=x*f*u-d*b*u-x*l*p+a*b*p+d*l*y-a*f*y,C=e*w+n*E+r*S+s*A;if(C===0)return this.set(0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0);let L=1/C;return t[0]=w*L,t[1]=(b*p*s-f*y*s-b*r*g+n*y*g+f*r*_-n*p*_)*L,t[2]=(l*y*s-b*u*s+b*r*h-n*y*h-l*r*_+n*u*_)*L,t[3]=(f*u*s-l*p*s-f*r*h+n*p*h+l*r*g-n*u*g)*L,t[4]=E*L,t[5]=(d*y*s-x*p*s+x*r*g-e*y*g-d*r*_+e*p*_)*L,t[6]=(x*u*s-a*y*s-x*r*h+e*y*h+a*r*_-e*u*_)*L,t[7]=(a*p*s-d*u*s+d*r*h-e*p*h-a*r*g+e*u*g)*L,t[8]=S*L,t[9]=(x*f*s-d*b*s-x*n*g+e*b*g+d*n*_-e*f*_)*L,t[10]=(a*b*s-x*l*s+x*n*h-e*b*h-a*n*_+e*l*_)*L,t[11]=(d*l*s-a*f*s-d*n*h+e*f*h+a*n*g-e*l*g)*L,t[12]=A*L,t[13]=(d*b*r-x*f*r+x*n*p-e*b*p-d*n*y+e*f*y)*L,t[14]=(x*l*r-a*b*r-x*n*u+e*b*u+a*n*y-e*l*y)*L,t[15]=(a*f*r-d*l*r+d*n*u-e*f*u-a*n*p+e*l*p)*L,this}scale(t){let e=this.elements,n=t.x,r=t.y,s=t.z;return e[0]*=n,e[4]*=r,e[8]*=s,e[1]*=n,e[5]*=r,e[9]*=s,e[2]*=n,e[6]*=r,e[10]*=s,e[3]*=n,e[7]*=r,e[11]*=s,this}getMaxScaleOnAxis(){let t=this.elements,e=t[0]*t[0]+t[1]*t[1]+t[2]*t[2],n=t[4]*t[4]+t[5]*t[5]+t[6]*t[6],r=t[8]*t[8]+t[9]*t[9]+t[10]*t[10];return Math.sqrt(Math.max(e,n,r))}makeTranslation(t,e,n){return t.isVector3?this.set(1,0,0,t.x,0,1,0,t.y,0,0,1,t.z,0,0,0,1):this.set(1,0,0,t,0,1,0,e,0,0,1,n,0,0,0,1),this}makeRotationX(t){let e=Math.cos(t),n=Math.sin(t);return this.set(1,0,0,0,0,e,-n,0,0,n,e,0,0,0,0,1),this}makeRotationY(t){let e=Math.cos(t),n=Math.sin(t);return this.set(e,0,n,0,0,1,0,0,-n,0,e,0,0,0,0,1),this}makeRotationZ(t){let e=Math.cos(t),n=Math.sin(t);return this.set(e,-n,0,0,n,e,0,0,0,0,1,0,0,0,0,1),this}makeRotationAxis(t,e){let n=Math.cos(e),r=Math.sin(e),s=1-n,a=t.x,l=t.y,u=t.z,h=s*a,d=s*l;return this.set(h*a+n,h*l-r*u,h*u+r*l,0,h*l+r*u,d*l+n,d*u-r*a,0,h*u-r*l,d*u+r*a,s*u*u+n,0,0,0,0,1),this}makeScale(t,e,n){return this.set(t,0,0,0,0,e,0,0,0,0,n,0,0,0,0,1),this}makeShear(t,e,n,r,s,a){return this.set(1,n,s,0,t,1,a,0,e,r,1,0,0,0,0,1),this}compose(t,e,n){let r=this.elements,s=e._x,a=e._y,l=e._z,u=e._w,h=s+s,d=a+a,f=l+l,p=s*h,g=s*d,x=s*f,b=a*d,y=a*f,_=l*f,w=u*h,E=u*d,S=u*f,A=n.x,C=n.y,L=n.z;return r[0]=(1-(b+_))*A,r[1]=(g+S)*A,r[2]=(x-E)*A,r[3]=0,r[4]=(g-S)*C,r[5]=(1-(p+_))*C,r[6]=(y+w)*C,r[7]=0,r[8]=(x+E)*L,r[9]=(y-w)*L,r[10]=(1-(p+b))*L,r[11]=0,r[12]=t.x,r[13]=t.y,r[14]=t.z,r[15]=1,this}decompose(t,e,n){let r=this.elements,s=zs.set(r[0],r[1],r[2]).length(),a=zs.set(r[4],r[5],r[6]).length(),l=zs.set(r[8],r[9],r[10]).length();this.determinant()<0&&(s=-s),t.x=r[12],t.y=r[13],t.z=r[14],yi.copy(this);let h=1/s,d=1/a,f=1/l;return yi.elements[0]*=h,yi.elements[1]*=h,yi.elements[2]*=h,yi.elements[4]*=d,yi.elements[5]*=d,yi.elements[6]*=d,yi.elements[8]*=f,yi.elements[9]*=f,yi.elements[10]*=f,e.setFromRotationMatrix(yi),n.x=s,n.y=a,n.z=l,this}makePerspective(t,e,n,r,s,a,l=bi,u=!1){let h=this.elements,d=2*s/(e-t),f=2*s/(n-r),p=(e+t)/(e-t),g=(n+r)/(n-r),x,b;if(u)x=s/(a-s),b=a*s/(a-s);else if(l===bi)x=-(a+s)/(a-s),b=-2*a*s/(a-s);else if(l===Jo)x=-a/(a-s),b=-a*s/(a-s);else throw new Error("THREE.Matrix4.makePerspective(): Invalid coordinate system: "+l);return h[0]=d,h[4]=0,h[8]=p,h[12]=0,h[1]=0,h[5]=f,h[9]=g,h[13]=0,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=-1,h[15]=0,this}makeOrthographic(t,e,n,r,s,a,l=bi,u=!1){let h=this.elements,d=2/(e-t),f=2/(n-r),p=-(e+t)/(e-t),g=-(n+r)/(n-r),x,b;if(u)x=1/(a-s),b=a/(a-s);else if(l===bi)x=-2/(a-s),b=-(a+s)/(a-s);else if(l===Jo)x=-1/(a-s),b=-s/(a-s);else throw new Error("THREE.Matrix4.makeOrthographic(): Invalid coordinate system: "+l);return h[0]=d,h[4]=0,h[8]=0,h[12]=p,h[1]=0,h[5]=f,h[9]=0,h[13]=g,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=0,h[15]=1,this}equals(t){let e=this.elements,n=t.elements;for(let r=0;r<16;r++)if(e[r]!==n[r])return!1;return!0}fromArray(t,e=0){for(let n=0;n<16;n++)this.elements[n]=t[n+e];return this}toArray(t=[],e=0){let n=this.elements;return t[e]=n[0],t[e+1]=n[1],t[e+2]=n[2],t[e+3]=n[3],t[e+4]=n[4],t[e+5]=n[5],t[e+6]=n[6],t[e+7]=n[7],t[e+8]=n[8],t[e+9]=n[9],t[e+10]=n[10],t[e+11]=n[11],t[e+12]=n[12],t[e+13]=n[13],t[e+14]=n[14],t[e+15]=n[15],t}},zs=new K,yi=new Le,T1=new K(0,0,0),A1=new K(1,1,1),xr=new K,Rc=new K,qn=new K,$p=new Le,Yp=new si,Cn=class i{constructor(t=0,e=0,n=0,r=i.DEFAULT_ORDER){this.isEuler=!0,this._x=t,this._y=e,this._z=n,this._order=r}get x(){return this._x}set x(t){this._x=t,this._onChangeCallback()}get y(){return this._y}set y(t){this._y=t,this._onChangeCallback()}get z(){return this._z}set z(t){this._z=t,this._onChangeCallback()}get order(){return this._order}set order(t){this._order=t,this._onChangeCallback()}set(t,e,n,r=this._order){return this._x=t,this._y=e,this._z=n,this._order=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._order)}copy(t){return this._x=t._x,this._y=t._y,this._z=t._z,this._order=t._order,this._onChangeCallback(),this}setFromRotationMatrix(t,e=this._order,n=!0){let r=t.elements,s=r[0],a=r[4],l=r[8],u=r[1],h=r[5],d=r[9],f=r[2],p=r[6],g=r[10];switch(e){case"XYZ":this._y=Math.asin(Ee(l,-1,1)),Math.abs(l)<.9999999?(this._x=Math.atan2(-d,g),this._z=Math.atan2(-a,s)):(this._x=Math.atan2(p,h),this._z=0);break;case"YXZ":this._x=Math.asin(-Ee(d,-1,1)),Math.abs(d)<.9999999?(this._y=Math.atan2(l,g),this._z=Math.atan2(u,h)):(this._y=Math.atan2(-f,s),this._z=0);break;case"ZXY":this._x=Math.asin(Ee(p,-1,1)),Math.abs(p)<.9999999?(this._y=Math.atan2(-f,g),this._z=Math.atan2(-a,h)):(this._y=0,this._z=Math.atan2(u,s));break;case"ZYX":this._y=Math.asin(-Ee(f,-1,1)),Math.abs(f)<.9999999?(this._x=Math.atan2(p,g),this._z=Math.atan2(u,s)):(this._x=0,this._z=Math.atan2(-a,h));break;case"YZX":this._z=Math.asin(Ee(u,-1,1)),Math.abs(u)<.9999999?(this._x=Math.atan2(-d,h),this._y=Math.atan2(-f,s)):(this._x=0,this._y=Math.atan2(l,g));break;case"XZY":this._z=Math.asin(-Ee(a,-1,1)),Math.abs(a)<.9999999?(this._x=Math.atan2(p,h),this._y=Math.atan2(l,s)):(this._x=Math.atan2(-d,g),this._y=0);break;default:console.warn("THREE.Euler: .setFromRotationMatrix() encountered an unknown order: "+e)}return this._order=e,n===!0&&this._onChangeCallback(),this}setFromQuaternion(t,e,n){return $p.makeRotationFromQuaternion(t),this.setFromRotationMatrix($p,e,n)}setFromVector3(t,e=this._order){return this.set(t.x,t.y,t.z,e)}reorder(t){return Yp.setFromEuler(this),this.setFromQuaternion(Yp,t)}equals(t){return t._x===this._x&&t._y===this._y&&t._z===this._z&&t._order===this._order}fromArray(t){return this._x=t[0],this._y=t[1],this._z=t[2],t[3]!==void 0&&(this._order=t[3]),this._onChangeCallback(),this}toArray(t=[],e=0){return t[e]=this._x,t[e+1]=this._y,t[e+2]=this._z,t[e+3]=this._order,t}_onChange(t){return this._onChangeCallback=t,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._order}};Cn.DEFAULT_ORDER="XYZ";var ta=class{constructor(){this.mask=1}set(t){this.mask=(1<<t|0)>>>0}enable(t){this.mask|=1<<t|0}enableAll(){this.mask=-1}toggle(t){this.mask^=1<<t|0}disable(t){this.mask&=~(1<<t|0)}disableAll(){this.mask=0}test(t){return(this.mask&t.mask)!==0}isEnabled(t){return(this.mask&(1<<t|0))!==0}},C1=0,jp=new K,Vs=new si,rr=new Le,Pc=new K,Go=new K,R1=new K,P1=new si,Zp=new K(1,0,0),Jp=new K(0,1,0),Kp=new K(0,0,1),Qp={type:"added"},I1={type:"removed"},Hs={type:"childadded",child:null},Du={type:"childremoved",child:null},nn=class i extends cr{constructor(){super(),this.isObject3D=!0,Object.defineProperty(this,"id",{value:C1++}),this.uuid=Aa(),this.name="",this.type="Object3D",this.parent=null,this.children=[],this.up=i.DEFAULT_UP.clone();let t=new K,e=new Cn,n=new si,r=new K(1,1,1);function s(){n.setFromEuler(e,!1)}function a(){e.setFromQuaternion(n,void 0,!1)}e._onChange(s),n._onChange(a),Object.defineProperties(this,{position:{configurable:!0,enumerable:!0,value:t},rotation:{configurable:!0,enumerable:!0,value:e},quaternion:{configurable:!0,enumerable:!0,value:n},scale:{configurable:!0,enumerable:!0,value:r},modelViewMatrix:{value:new Le},normalMatrix:{value:new _e}}),this.matrix=new Le,this.matrixWorld=new Le,this.matrixAutoUpdate=i.DEFAULT_MATRIX_AUTO_UPDATE,this.matrixWorldAutoUpdate=i.DEFAULT_MATRIX_WORLD_AUTO_UPDATE,this.matrixWorldNeedsUpdate=!1,this.layers=new ta,this.visible=!0,this.castShadow=!1,this.receiveShadow=!1,this.frustumCulled=!0,this.renderOrder=0,this.animations=[],this.customDepthMaterial=void 0,this.customDistanceMaterial=void 0,this.userData={}}onBeforeShadow(){}onAfterShadow(){}onBeforeRender(){}onAfterRender(){}applyMatrix4(t){this.matrixAutoUpdate&&this.updateMatrix(),this.matrix.premultiply(t),this.matrix.decompose(this.position,this.quaternion,this.scale)}applyQuaternion(t){return this.quaternion.premultiply(t),this}setRotationFromAxisAngle(t,e){this.quaternion.setFromAxisAngle(t,e)}setRotationFromEuler(t){this.quaternion.setFromEuler(t,!0)}setRotationFromMatrix(t){this.quaternion.setFromRotationMatrix(t)}setRotationFromQuaternion(t){this.quaternion.copy(t)}rotateOnAxis(t,e){return Vs.setFromAxisAngle(t,e),this.quaternion.multiply(Vs),this}rotateOnWorldAxis(t,e){return Vs.setFromAxisAngle(t,e),this.quaternion.premultiply(Vs),this}rotateX(t){return this.rotateOnAxis(Zp,t)}rotateY(t){return this.rotateOnAxis(Jp,t)}rotateZ(t){return this.rotateOnAxis(Kp,t)}translateOnAxis(t,e){return jp.copy(t).applyQuaternion(this.quaternion),this.position.add(jp.multiplyScalar(e)),this}translateX(t){return this.translateOnAxis(Zp,t)}translateY(t){return this.translateOnAxis(Jp,t)}translateZ(t){return this.translateOnAxis(Kp,t)}localToWorld(t){return this.updateWorldMatrix(!0,!1),t.applyMatrix4(this.matrixWorld)}worldToLocal(t){return this.updateWorldMatrix(!0,!1),t.applyMatrix4(rr.copy(this.matrixWorld).invert())}lookAt(t,e,n){t.isVector3?Pc.copy(t):Pc.set(t,e,n);let r=this.parent;this.updateWorldMatrix(!0,!1),Go.setFromMatrixPosition(this.matrixWorld),this.isCamera||this.isLight?rr.lookAt(Go,Pc,this.up):rr.lookAt(Pc,Go,this.up),this.quaternion.setFromRotationMatrix(rr),r&&(rr.extractRotation(r.matrixWorld),Vs.setFromRotationMatrix(rr),this.quaternion.premultiply(Vs.invert()))}add(t){if(arguments.length>1){for(let e=0;e<arguments.length;e++)this.add(arguments[e]);return this}return t===this?(console.error("THREE.Object3D.add: object can't be added as a child of itself.",t),this):(t&&t.isObject3D?(t.removeFromParent(),t.parent=this,this.children.push(t),t.dispatchEvent(Qp),Hs.child=t,this.dispatchEvent(Hs),Hs.child=null):console.error("THREE.Object3D.add: object not an instance of THREE.Object3D.",t),this)}remove(t){if(arguments.length>1){for(let n=0;n<arguments.length;n++)this.remove(arguments[n]);return this}let e=this.children.indexOf(t);return e!==-1&&(t.parent=null,this.children.splice(e,1),t.dispatchEvent(I1),Du.child=t,this.dispatchEvent(Du),Du.child=null),this}removeFromParent(){let t=this.parent;return t!==null&&t.remove(this),this}clear(){return this.remove(...this.children)}attach(t){return this.updateWorldMatrix(!0,!1),rr.copy(this.matrixWorld).invert(),t.parent!==null&&(t.parent.updateWorldMatrix(!0,!1),rr.multiply(t.parent.matrixWorld)),t.applyMatrix4(rr),t.removeFromParent(),t.parent=this,this.children.push(t),t.updateWorldMatrix(!1,!0),t.dispatchEvent(Qp),Hs.child=t,this.dispatchEvent(Hs),Hs.child=null,this}getObjectById(t){return this.getObjectByProperty("id",t)}getObjectByName(t){return this.getObjectByProperty("name",t)}getObjectByProperty(t,e){if(this[t]===e)return this;for(let n=0,r=this.children.length;n<r;n++){let a=this.children[n].getObjectByProperty(t,e);if(a!==void 0)return a}}getObjectsByProperty(t,e,n=[]){this[t]===e&&n.push(this);let r=this.children;for(let s=0,a=r.length;s<a;s++)r[s].getObjectsByProperty(t,e,n);return n}getWorldPosition(t){return this.updateWorldMatrix(!0,!1),t.setFromMatrixPosition(this.matrixWorld)}getWorldQuaternion(t){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(Go,t,R1),t}getWorldScale(t){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(Go,P1,t),t}getWorldDirection(t){this.updateWorldMatrix(!0,!1);let e=this.matrixWorld.elements;return t.set(e[8],e[9],e[10]).normalize()}raycast(){}traverse(t){t(this);let e=this.children;for(let n=0,r=e.length;n<r;n++)e[n].traverse(t)}traverseVisible(t){if(this.visible===!1)return;t(this);let e=this.children;for(let n=0,r=e.length;n<r;n++)e[n].traverseVisible(t)}traverseAncestors(t){let e=this.parent;e!==null&&(t(e),e.traverseAncestors(t))}updateMatrix(){this.matrix.compose(this.position,this.quaternion,this.scale),this.matrixWorldNeedsUpdate=!0}updateMatrixWorld(t){this.matrixAutoUpdate&&this.updateMatrix(),(this.matrixWorldNeedsUpdate||t)&&(this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),this.matrixWorldNeedsUpdate=!1,t=!0);let e=this.children;for(let n=0,r=e.length;n<r;n++)e[n].updateMatrixWorld(t)}updateWorldMatrix(t,e){let n=this.parent;if(t===!0&&n!==null&&n.updateWorldMatrix(!0,!1),this.matrixAutoUpdate&&this.updateMatrix(),this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),e===!0){let r=this.children;for(let s=0,a=r.length;s<a;s++)r[s].updateWorldMatrix(!1,!0)}}toJSON(t){let e=t===void 0||typeof t=="string",n={};e&&(t={geometries:{},materials:{},textures:{},images:{},shapes:{},skeletons:{},animations:{},nodes:{}},n.metadata={version:4.7,type:"Object",generator:"Object3D.toJSON"});let r={};r.uuid=this.uuid,r.type=this.type,this.name!==""&&(r.name=this.name),this.castShadow===!0&&(r.castShadow=!0),this.receiveShadow===!0&&(r.receiveShadow=!0),this.visible===!1&&(r.visible=!1),this.frustumCulled===!1&&(r.frustumCulled=!1),this.renderOrder!==0&&(r.renderOrder=this.renderOrder),Object.keys(this.userData).length>0&&(r.userData=this.userData),r.layers=this.layers.mask,r.matrix=this.matrix.toArray(),r.up=this.up.toArray(),this.matrixAutoUpdate===!1&&(r.matrixAutoUpdate=!1),this.isInstancedMesh&&(r.type="InstancedMesh",r.count=this.count,r.instanceMatrix=this.instanceMatrix.toJSON(),this.instanceColor!==null&&(r.instanceColor=this.instanceColor.toJSON())),this.isBatchedMesh&&(r.type="BatchedMesh",r.perObjectFrustumCulled=this.perObjectFrustumCulled,r.sortObjects=this.sortObjects,r.drawRanges=this._drawRanges,r.reservedRanges=this._reservedRanges,r.geometryInfo=this._geometryInfo.map(l=>({...l,boundingBox:l.boundingBox?l.boundingBox.toJSON():void 0,boundingSphere:l.boundingSphere?l.boundingSphere.toJSON():void 0})),r.instanceInfo=this._instanceInfo.map(l=>({...l})),r.availableInstanceIds=this._availableInstanceIds.slice(),r.availableGeometryIds=this._availableGeometryIds.slice(),r.nextIndexStart=this._nextIndexStart,r.nextVertexStart=this._nextVertexStart,r.geometryCount=this._geometryCount,r.maxInstanceCount=this._maxInstanceCount,r.maxVertexCount=this._maxVertexCount,r.maxIndexCount=this._maxIndexCount,r.geometryInitialized=this._geometryInitialized,r.matricesTexture=this._matricesTexture.toJSON(t),r.indirectTexture=this._indirectTexture.toJSON(t),this._colorsTexture!==null&&(r.colorsTexture=this._colorsTexture.toJSON(t)),this.boundingSphere!==null&&(r.boundingSphere=this.boundingSphere.toJSON()),this.boundingBox!==null&&(r.boundingBox=this.boundingBox.toJSON()));function s(l,u){return l[u.uuid]===void 0&&(l[u.uuid]=u.toJSON(t)),u.uuid}if(this.isScene)this.background&&(this.background.isColor?r.background=this.background.toJSON():this.background.isTexture&&(r.background=this.background.toJSON(t).uuid)),this.environment&&this.environment.isTexture&&this.environment.isRenderTargetTexture!==!0&&(r.environment=this.environment.toJSON(t).uuid);else if(this.isMesh||this.isLine||this.isPoints){r.geometry=s(t.geometries,this.geometry);let l=this.geometry.parameters;if(l!==void 0&&l.shapes!==void 0){let u=l.shapes;if(Array.isArray(u))for(let h=0,d=u.length;h<d;h++){let f=u[h];s(t.shapes,f)}else s(t.shapes,u)}}if(this.isSkinnedMesh&&(r.bindMode=this.bindMode,r.bindMatrix=this.bindMatrix.toArray(),this.skeleton!==void 0&&(s(t.skeletons,this.skeleton),r.skeleton=this.skeleton.uuid)),this.material!==void 0)if(Array.isArray(this.material)){let l=[];for(let u=0,h=this.material.length;u<h;u++)l.push(s(t.materials,this.material[u]));r.material=l}else r.material=s(t.materials,this.material);if(this.children.length>0){r.children=[];for(let l=0;l<this.children.length;l++)r.children.push(this.children[l].toJSON(t).object)}if(this.animations.length>0){r.animations=[];for(let l=0;l<this.animations.length;l++){let u=this.animations[l];r.animations.push(s(t.animations,u))}}if(e){let l=a(t.geometries),u=a(t.materials),h=a(t.textures),d=a(t.images),f=a(t.shapes),p=a(t.skeletons),g=a(t.animations),x=a(t.nodes);l.length>0&&(n.geometries=l),u.length>0&&(n.materials=u),h.length>0&&(n.textures=h),d.length>0&&(n.images=d),f.length>0&&(n.shapes=f),p.length>0&&(n.skeletons=p),g.length>0&&(n.animations=g),x.length>0&&(n.nodes=x)}return n.object=r,n;function a(l){let u=[];for(let h in l){let d=l[h];delete d.metadata,u.push(d)}return u}}clone(t){return new this.constructor().copy(this,t)}copy(t,e=!0){if(this.name=t.name,this.up.copy(t.up),this.position.copy(t.position),this.rotation.order=t.rotation.order,this.quaternion.copy(t.quaternion),this.scale.copy(t.scale),this.matrix.copy(t.matrix),this.matrixWorld.copy(t.matrixWorld),this.matrixAutoUpdate=t.matrixAutoUpdate,this.matrixWorldAutoUpdate=t.matrixWorldAutoUpdate,this.matrixWorldNeedsUpdate=t.matrixWorldNeedsUpdate,this.layers.mask=t.layers.mask,this.visible=t.visible,this.castShadow=t.castShadow,this.receiveShadow=t.receiveShadow,this.frustumCulled=t.frustumCulled,this.renderOrder=t.renderOrder,this.animations=t.animations.slice(),this.userData=JSON.parse(JSON.stringify(t.userData)),e===!0)for(let n=0;n<t.children.length;n++){let r=t.children[n];this.add(r.clone())}return this}};nn.DEFAULT_UP=new K(0,1,0);nn.DEFAULT_MATRIX_AUTO_UPDATE=!0;nn.DEFAULT_MATRIX_WORLD_AUTO_UPDATE=!0;var xi=new K,sr=new K,Fu=new K,or=new K,Gs=new K,Ws=new K,tm=new K,Lu=new K,Uu=new K,Nu=new K,Ou=new De,ku=new De,Bu=new De,Mr=class i{constructor(t=new K,e=new K,n=new K){this.a=t,this.b=e,this.c=n}static getNormal(t,e,n,r){r.subVectors(n,e),xi.subVectors(t,e),r.cross(xi);let s=r.lengthSq();return s>0?r.multiplyScalar(1/Math.sqrt(s)):r.set(0,0,0)}static getBarycoord(t,e,n,r,s){xi.subVectors(r,e),sr.subVectors(n,e),Fu.subVectors(t,e);let a=xi.dot(xi),l=xi.dot(sr),u=xi.dot(Fu),h=sr.dot(sr),d=sr.dot(Fu),f=a*h-l*l;if(f===0)return s.set(0,0,0),null;let p=1/f,g=(h*u-l*d)*p,x=(a*d-l*u)*p;return s.set(1-g-x,x,g)}static containsPoint(t,e,n,r){return this.getBarycoord(t,e,n,r,or)===null?!1:or.x>=0&&or.y>=0&&or.x+or.y<=1}static getInterpolation(t,e,n,r,s,a,l,u){return this.getBarycoord(t,e,n,r,or)===null?(u.x=0,u.y=0,"z"in u&&(u.z=0),"w"in u&&(u.w=0),null):(u.setScalar(0),u.addScaledVector(s,or.x),u.addScaledVector(a,or.y),u.addScaledVector(l,or.z),u)}static getInterpolatedAttribute(t,e,n,r,s,a){return Ou.setScalar(0),ku.setScalar(0),Bu.setScalar(0),Ou.fromBufferAttribute(t,e),ku.fromBufferAttribute(t,n),Bu.fromBufferAttribute(t,r),a.setScalar(0),a.addScaledVector(Ou,s.x),a.addScaledVector(ku,s.y),a.addScaledVector(Bu,s.z),a}static isFrontFacing(t,e,n,r){return xi.subVectors(n,e),sr.subVectors(t,e),xi.cross(sr).dot(r)<0}set(t,e,n){return this.a.copy(t),this.b.copy(e),this.c.copy(n),this}setFromPointsAndIndices(t,e,n,r){return this.a.copy(t[e]),this.b.copy(t[n]),this.c.copy(t[r]),this}setFromAttributeAndIndices(t,e,n,r){return this.a.fromBufferAttribute(t,e),this.b.fromBufferAttribute(t,n),this.c.fromBufferAttribute(t,r),this}clone(){return new this.constructor().copy(this)}copy(t){return this.a.copy(t.a),this.b.copy(t.b),this.c.copy(t.c),this}getArea(){return xi.subVectors(this.c,this.b),sr.subVectors(this.a,this.b),xi.cross(sr).length()*.5}getMidpoint(t){return t.addVectors(this.a,this.b).add(this.c).multiplyScalar(1/3)}getNormal(t){return i.getNormal(this.a,this.b,this.c,t)}getPlane(t){return t.setFromCoplanarPoints(this.a,this.b,this.c)}getBarycoord(t,e){return i.getBarycoord(t,this.a,this.b,this.c,e)}getInterpolation(t,e,n,r,s){return i.getInterpolation(t,this.a,this.b,this.c,e,n,r,s)}containsPoint(t){return i.containsPoint(t,this.a,this.b,this.c)}isFrontFacing(t){return i.isFrontFacing(this.a,this.b,this.c,t)}intersectsBox(t){return t.intersectsTriangle(this)}closestPointToPoint(t,e){let n=this.a,r=this.b,s=this.c,a,l;Gs.subVectors(r,n),Ws.subVectors(s,n),Lu.subVectors(t,n);let u=Gs.dot(Lu),h=Ws.dot(Lu);if(u<=0&&h<=0)return e.copy(n);Uu.subVectors(t,r);let d=Gs.dot(Uu),f=Ws.dot(Uu);if(d>=0&&f<=d)return e.copy(r);let p=u*f-d*h;if(p<=0&&u>=0&&d<=0)return a=u/(u-d),e.copy(n).addScaledVector(Gs,a);Nu.subVectors(t,s);let g=Gs.dot(Nu),x=Ws.dot(Nu);if(x>=0&&g<=x)return e.copy(s);let b=g*h-u*x;if(b<=0&&h>=0&&x<=0)return l=h/(h-x),e.copy(n).addScaledVector(Ws,l);let y=d*x-g*f;if(y<=0&&f-d>=0&&g-x>=0)return tm.subVectors(s,r),l=(f-d)/(f-d+(g-x)),e.copy(r).addScaledVector(tm,l);let _=1/(y+b+p);return a=b*_,l=p*_,e.copy(n).addScaledVector(Gs,a).addScaledVector(Ws,l)}equals(t){return t.a.equals(this.a)&&t.b.equals(this.b)&&t.c.equals(this.c)}},og={aliceblue:15792383,antiquewhite:16444375,aqua:65535,aquamarine:8388564,azure:15794175,beige:16119260,bisque:16770244,black:0,blanchedalmond:16772045,blue:255,blueviolet:9055202,brown:10824234,burlywood:14596231,cadetblue:6266528,chartreuse:8388352,chocolate:13789470,coral:16744272,cornflowerblue:6591981,cornsilk:16775388,crimson:14423100,cyan:65535,darkblue:139,darkcyan:35723,darkgoldenrod:12092939,darkgray:11119017,darkgreen:25600,darkgrey:11119017,darkkhaki:12433259,darkmagenta:9109643,darkolivegreen:5597999,darkorange:16747520,darkorchid:10040012,darkred:9109504,darksalmon:15308410,darkseagreen:9419919,darkslateblue:4734347,darkslategray:3100495,darkslategrey:3100495,darkturquoise:52945,darkviolet:9699539,deeppink:16716947,deepskyblue:49151,dimgray:6908265,dimgrey:6908265,dodgerblue:2003199,firebrick:11674146,floralwhite:16775920,forestgreen:2263842,fuchsia:16711935,gainsboro:14474460,ghostwhite:16316671,gold:16766720,goldenrod:14329120,gray:8421504,green:32768,greenyellow:11403055,grey:8421504,honeydew:15794160,hotpink:16738740,indianred:13458524,indigo:4915330,ivory:16777200,khaki:15787660,lavender:15132410,lavenderblush:16773365,lawngreen:8190976,lemonchiffon:16775885,lightblue:11393254,lightcoral:15761536,lightcyan:14745599,lightgoldenrodyellow:16448210,lightgray:13882323,lightgreen:9498256,lightgrey:13882323,lightpink:16758465,lightsalmon:16752762,lightseagreen:2142890,lightskyblue:8900346,lightslategray:7833753,lightslategrey:7833753,lightsteelblue:11584734,lightyellow:16777184,lime:65280,limegreen:3329330,linen:16445670,magenta:16711935,maroon:8388608,mediumaquamarine:6737322,mediumblue:205,mediumorchid:12211667,mediumpurple:9662683,mediumseagreen:3978097,mediumslateblue:8087790,mediumspringgreen:64154,mediumturquoise:4772300,mediumvioletred:13047173,midnightblue:1644912,mintcream:16121850,mistyrose:16770273,moccasin:16770229,navajowhite:16768685,navy:128,oldlace:16643558,olive:8421376,olivedrab:7048739,orange:16753920,orangered:16729344,orchid:14315734,palegoldenrod:15657130,palegreen:10025880,paleturquoise:11529966,palevioletred:14381203,papayawhip:16773077,peachpuff:16767673,peru:13468991,pink:16761035,plum:14524637,powderblue:11591910,purple:8388736,rebeccapurple:6697881,red:16711680,rosybrown:12357519,royalblue:4286945,saddlebrown:9127187,salmon:16416882,sandybrown:16032864,seagreen:3050327,seashell:16774638,sienna:10506797,silver:12632256,skyblue:8900331,slateblue:6970061,slategray:7372944,slategrey:7372944,snow:16775930,springgreen:65407,steelblue:4620980,tan:13808780,teal:32896,thistle:14204888,tomato:16737095,turquoise:4251856,violet:15631086,wheat:16113331,white:16777215,whitesmoke:16119285,yellow:16776960,yellowgreen:10145074},br={h:0,s:0,l:0},Ic={h:0,s:0,l:0};function zu(i,t,e){return e<0&&(e+=1),e>1&&(e-=1),e<1/6?i+(t-i)*6*e:e<1/2?t:e<2/3?i+(t-i)*6*(2/3-e):i}var qt=class{constructor(t,e,n){return this.isColor=!0,this.r=1,this.g=1,this.b=1,this.set(t,e,n)}set(t,e,n){if(e===void 0&&n===void 0){let r=t;r&&r.isColor?this.copy(r):typeof r=="number"?this.setHex(r):typeof r=="string"&&this.setStyle(r)}else this.setRGB(t,e,n);return this}setScalar(t){return this.r=t,this.g=t,this.b=t,this}setHex(t,e=wn){return t=Math.floor(t),this.r=(t>>16&255)/255,this.g=(t>>8&255)/255,this.b=(t&255)/255,Ae.colorSpaceToWorking(this,e),this}setRGB(t,e,n,r=Ae.workingColorSpace){return this.r=t,this.g=e,this.b=n,Ae.colorSpaceToWorking(this,r),this}setHSL(t,e,n,r=Ae.workingColorSpace){if(t=b1(t,1),e=Ee(e,0,1),n=Ee(n,0,1),e===0)this.r=this.g=this.b=n;else{let s=n<=.5?n*(1+e):n+e-n*e,a=2*n-s;this.r=zu(a,s,t+1/3),this.g=zu(a,s,t),this.b=zu(a,s,t-1/3)}return Ae.colorSpaceToWorking(this,r),this}setStyle(t,e=wn){function n(s){s!==void 0&&parseFloat(s)<1&&console.warn("THREE.Color: Alpha component of "+t+" will be ignored.")}let r;if(r=/^(\w+)\(([^\)]*)\)/.exec(t)){let s,a=r[1],l=r[2];switch(a){case"rgb":case"rgba":if(s=/^\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setRGB(Math.min(255,parseInt(s[1],10))/255,Math.min(255,parseInt(s[2],10))/255,Math.min(255,parseInt(s[3],10))/255,e);if(s=/^\s*(\d+)\%\s*,\s*(\d+)\%\s*,\s*(\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setRGB(Math.min(100,parseInt(s[1],10))/100,Math.min(100,parseInt(s[2],10))/100,Math.min(100,parseInt(s[3],10))/100,e);break;case"hsl":case"hsla":if(s=/^\s*(\d*\.?\d+)\s*,\s*(\d*\.?\d+)\%\s*,\s*(\d*\.?\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setHSL(parseFloat(s[1])/360,parseFloat(s[2])/100,parseFloat(s[3])/100,e);break;default:console.warn("THREE.Color: Unknown color model "+t)}}else if(r=/^\#([A-Fa-f\d]+)$/.exec(t)){let s=r[1],a=s.length;if(a===3)return this.setRGB(parseInt(s.charAt(0),16)/15,parseInt(s.charAt(1),16)/15,parseInt(s.charAt(2),16)/15,e);if(a===6)return this.setHex(parseInt(s,16),e);console.warn("THREE.Color: Invalid hex color "+t)}else if(t&&t.length>0)return this.setColorName(t,e);return this}setColorName(t,e=wn){let n=og[t.toLowerCase()];return n!==void 0?this.setHex(n,e):console.warn("THREE.Color: Unknown color "+t),this}clone(){return new this.constructor(this.r,this.g,this.b)}copy(t){return this.r=t.r,this.g=t.g,this.b=t.b,this}copySRGBToLinear(t){return this.r=ar(t.r),this.g=ar(t.g),this.b=ar(t.b),this}copyLinearToSRGB(t){return this.r=js(t.r),this.g=js(t.g),this.b=js(t.b),this}convertSRGBToLinear(){return this.copySRGBToLinear(this),this}convertLinearToSRGB(){return this.copyLinearToSRGB(this),this}getHex(t=wn){return Ae.workingToColorSpace(vn.copy(this),t),Math.round(Ee(vn.r*255,0,255))*65536+Math.round(Ee(vn.g*255,0,255))*256+Math.round(Ee(vn.b*255,0,255))}getHexString(t=wn){return("000000"+this.getHex(t).toString(16)).slice(-6)}getHSL(t,e=Ae.workingColorSpace){Ae.workingToColorSpace(vn.copy(this),e);let n=vn.r,r=vn.g,s=vn.b,a=Math.max(n,r,s),l=Math.min(n,r,s),u,h,d=(l+a)/2;if(l===a)u=0,h=0;else{let f=a-l;switch(h=d<=.5?f/(a+l):f/(2-a-l),a){case n:u=(r-s)/f+(r<s?6:0);break;case r:u=(s-n)/f+2;break;case s:u=(n-r)/f+4;break}u/=6}return t.h=u,t.s=h,t.l=d,t}getRGB(t,e=Ae.workingColorSpace){return Ae.workingToColorSpace(vn.copy(this),e),t.r=vn.r,t.g=vn.g,t.b=vn.b,t}getStyle(t=wn){Ae.workingToColorSpace(vn.copy(this),t);let e=vn.r,n=vn.g,r=vn.b;return t!==wn?`color(${t} ${e.toFixed(3)} ${n.toFixed(3)} ${r.toFixed(3)})`:`rgb(${Math.round(e*255)},${Math.round(n*255)},${Math.round(r*255)})`}offsetHSL(t,e,n){return this.getHSL(br),this.setHSL(br.h+t,br.s+e,br.l+n)}add(t){return this.r+=t.r,this.g+=t.g,this.b+=t.b,this}addColors(t,e){return this.r=t.r+e.r,this.g=t.g+e.g,this.b=t.b+e.b,this}addScalar(t){return this.r+=t,this.g+=t,this.b+=t,this}sub(t){return this.r=Math.max(0,this.r-t.r),this.g=Math.max(0,this.g-t.g),this.b=Math.max(0,this.b-t.b),this}multiply(t){return this.r*=t.r,this.g*=t.g,this.b*=t.b,this}multiplyScalar(t){return this.r*=t,this.g*=t,this.b*=t,this}lerp(t,e){return this.r+=(t.r-this.r)*e,this.g+=(t.g-this.g)*e,this.b+=(t.b-this.b)*e,this}lerpColors(t,e,n){return this.r=t.r+(e.r-t.r)*n,this.g=t.g+(e.g-t.g)*n,this.b=t.b+(e.b-t.b)*n,this}lerpHSL(t,e){this.getHSL(br),t.getHSL(Ic);let n=Su(br.h,Ic.h,e),r=Su(br.s,Ic.s,e),s=Su(br.l,Ic.l,e);return this.setHSL(n,r,s),this}setFromVector3(t){return this.r=t.x,this.g=t.y,this.b=t.z,this}applyMatrix3(t){let e=this.r,n=this.g,r=this.b,s=t.elements;return this.r=s[0]*e+s[3]*n+s[6]*r,this.g=s[1]*e+s[4]*n+s[7]*r,this.b=s[2]*e+s[5]*n+s[8]*r,this}equals(t){return t.r===this.r&&t.g===this.g&&t.b===this.b}fromArray(t,e=0){return this.r=t[e],this.g=t[e+1],this.b=t[e+2],this}toArray(t=[],e=0){return t[e]=this.r,t[e+1]=this.g,t[e+2]=this.b,t}fromBufferAttribute(t,e){return this.r=t.getX(e),this.g=t.getY(e),this.b=t.getZ(e),this}toJSON(){return this.getHex()}*[Symbol.iterator](){yield this.r,yield this.g,yield this.b}},vn=new qt;qt.NAMES=og;var D1=0,wi=class extends cr{constructor(){super(),this.isMaterial=!0,Object.defineProperty(this,"id",{value:D1++}),this.uuid=Aa(),this.name="",this.type="Material",this.blending=os,this.side=Mi,this.vertexColors=!1,this.opacity=1,this.transparent=!1,this.alphaHash=!1,this.blendSrc=Yc,this.blendDst=jc,this.blendEquation=Er,this.blendSrcAlpha=null,this.blendDstAlpha=null,this.blendEquationAlpha=null,this.blendColor=new qt(0,0,0),this.blendAlpha=0,this.depthFunc=as,this.depthTest=!0,this.depthWrite=!0,this.stencilWriteMask=255,this.stencilFunc=Zu,this.stencilRef=0,this.stencilFuncMask=255,this.stencilFail=ss,this.stencilZFail=ss,this.stencilZPass=ss,this.stencilWrite=!1,this.clippingPlanes=null,this.clipIntersection=!1,this.clipShadows=!1,this.shadowSide=null,this.colorWrite=!0,this.precision=null,this.polygonOffset=!1,this.polygonOffsetFactor=0,this.polygonOffsetUnits=0,this.dithering=!1,this.alphaToCoverage=!1,this.premultipliedAlpha=!1,this.forceSinglePass=!1,this.allowOverride=!0,this.visible=!0,this.toneMapped=!0,this.userData={},this.version=0,this._alphaTest=0}get alphaTest(){return this._alphaTest}set alphaTest(t){this._alphaTest>0!=t>0&&this.version++,this._alphaTest=t}onBeforeRender(){}onBeforeCompile(){}customProgramCacheKey(){return this.onBeforeCompile.toString()}setValues(t){if(t!==void 0)for(let e in t){let n=t[e];if(n===void 0){console.warn(`THREE.Material: parameter '${e}' has value of undefined.`);continue}let r=this[e];if(r===void 0){console.warn(`THREE.Material: '${e}' is not a property of THREE.${this.type}.`);continue}r&&r.isColor?r.set(n):r&&r.isVector3&&n&&n.isVector3?r.copy(n):this[e]=n}}toJSON(t){let e=t===void 0||typeof t=="string";e&&(t={textures:{},images:{}});let n={metadata:{version:4.7,type:"Material",generator:"Material.toJSON"}};n.uuid=this.uuid,n.type=this.type,this.name!==""&&(n.name=this.name),this.color&&this.color.isColor&&(n.color=this.color.getHex()),this.roughness!==void 0&&(n.roughness=this.roughness),this.metalness!==void 0&&(n.metalness=this.metalness),this.sheen!==void 0&&(n.sheen=this.sheen),this.sheenColor&&this.sheenColor.isColor&&(n.sheenColor=this.sheenColor.getHex()),this.sheenRoughness!==void 0&&(n.sheenRoughness=this.sheenRoughness),this.emissive&&this.emissive.isColor&&(n.emissive=this.emissive.getHex()),this.emissiveIntensity!==void 0&&this.emissiveIntensity!==1&&(n.emissiveIntensity=this.emissiveIntensity),this.specular&&this.specular.isColor&&(n.specular=this.specular.getHex()),this.specularIntensity!==void 0&&(n.specularIntensity=this.specularIntensity),this.specularColor&&this.specularColor.isColor&&(n.specularColor=this.specularColor.getHex()),this.shininess!==void 0&&(n.shininess=this.shininess),this.clearcoat!==void 0&&(n.clearcoat=this.clearcoat),this.clearcoatRoughness!==void 0&&(n.clearcoatRoughness=this.clearcoatRoughness),this.clearcoatMap&&this.clearcoatMap.isTexture&&(n.clearcoatMap=this.clearcoatMap.toJSON(t).uuid),this.clearcoatRoughnessMap&&this.clearcoatRoughnessMap.isTexture&&(n.clearcoatRoughnessMap=this.clearcoatRoughnessMap.toJSON(t).uuid),this.clearcoatNormalMap&&this.clearcoatNormalMap.isTexture&&(n.clearcoatNormalMap=this.clearcoatNormalMap.toJSON(t).uuid,n.clearcoatNormalScale=this.clearcoatNormalScale.toArray()),this.sheenColorMap&&this.sheenColorMap.isTexture&&(n.sheenColorMap=this.sheenColorMap.toJSON(t).uuid),this.sheenRoughnessMap&&this.sheenRoughnessMap.isTexture&&(n.sheenRoughnessMap=this.sheenRoughnessMap.toJSON(t).uuid),this.dispersion!==void 0&&(n.dispersion=this.dispersion),this.iridescence!==void 0&&(n.iridescence=this.iridescence),this.iridescenceIOR!==void 0&&(n.iridescenceIOR=this.iridescenceIOR),this.iridescenceThicknessRange!==void 0&&(n.iridescenceThicknessRange=this.iridescenceThicknessRange),this.iridescenceMap&&this.iridescenceMap.isTexture&&(n.iridescenceMap=this.iridescenceMap.toJSON(t).uuid),this.iridescenceThicknessMap&&this.iridescenceThicknessMap.isTexture&&(n.iridescenceThicknessMap=this.iridescenceThicknessMap.toJSON(t).uuid),this.anisotropy!==void 0&&(n.anisotropy=this.anisotropy),this.anisotropyRotation!==void 0&&(n.anisotropyRotation=this.anisotropyRotation),this.anisotropyMap&&this.anisotropyMap.isTexture&&(n.anisotropyMap=this.anisotropyMap.toJSON(t).uuid),this.map&&this.map.isTexture&&(n.map=this.map.toJSON(t).uuid),this.matcap&&this.matcap.isTexture&&(n.matcap=this.matcap.toJSON(t).uuid),this.alphaMap&&this.alphaMap.isTexture&&(n.alphaMap=this.alphaMap.toJSON(t).uuid),this.lightMap&&this.lightMap.isTexture&&(n.lightMap=this.lightMap.toJSON(t).uuid,n.lightMapIntensity=this.lightMapIntensity),this.aoMap&&this.aoMap.isTexture&&(n.aoMap=this.aoMap.toJSON(t).uuid,n.aoMapIntensity=this.aoMapIntensity),this.bumpMap&&this.bumpMap.isTexture&&(n.bumpMap=this.bumpMap.toJSON(t).uuid,n.bumpScale=this.bumpScale),this.normalMap&&this.normalMap.isTexture&&(n.normalMap=this.normalMap.toJSON(t).uuid,n.normalMapType=this.normalMapType,n.normalScale=this.normalScale.toArray()),this.displacementMap&&this.displacementMap.isTexture&&(n.displacementMap=this.displacementMap.toJSON(t).uuid,n.displacementScale=this.displacementScale,n.displacementBias=this.displacementBias),this.roughnessMap&&this.roughnessMap.isTexture&&(n.roughnessMap=this.roughnessMap.toJSON(t).uuid),this.metalnessMap&&this.metalnessMap.isTexture&&(n.metalnessMap=this.metalnessMap.toJSON(t).uuid),this.emissiveMap&&this.emissiveMap.isTexture&&(n.emissiveMap=this.emissiveMap.toJSON(t).uuid),this.specularMap&&this.specularMap.isTexture&&(n.specularMap=this.specularMap.toJSON(t).uuid),this.specularIntensityMap&&this.specularIntensityMap.isTexture&&(n.specularIntensityMap=this.specularIntensityMap.toJSON(t).uuid),this.specularColorMap&&this.specularColorMap.isTexture&&(n.specularColorMap=this.specularColorMap.toJSON(t).uuid),this.envMap&&this.envMap.isTexture&&(n.envMap=this.envMap.toJSON(t).uuid,this.combine!==void 0&&(n.combine=this.combine)),this.envMapRotation!==void 0&&(n.envMapRotation=this.envMapRotation.toArray()),this.envMapIntensity!==void 0&&(n.envMapIntensity=this.envMapIntensity),this.reflectivity!==void 0&&(n.reflectivity=this.reflectivity),this.refractionRatio!==void 0&&(n.refractionRatio=this.refractionRatio),this.gradientMap&&this.gradientMap.isTexture&&(n.gradientMap=this.gradientMap.toJSON(t).uuid),this.transmission!==void 0&&(n.transmission=this.transmission),this.transmissionMap&&this.transmissionMap.isTexture&&(n.transmissionMap=this.transmissionMap.toJSON(t).uuid),this.thickness!==void 0&&(n.thickness=this.thickness),this.thicknessMap&&this.thicknessMap.isTexture&&(n.thicknessMap=this.thicknessMap.toJSON(t).uuid),this.attenuationDistance!==void 0&&this.attenuationDistance!==1/0&&(n.attenuationDistance=this.attenuationDistance),this.attenuationColor!==void 0&&(n.attenuationColor=this.attenuationColor.getHex()),this.size!==void 0&&(n.size=this.size),this.shadowSide!==null&&(n.shadowSide=this.shadowSide),this.sizeAttenuation!==void 0&&(n.sizeAttenuation=this.sizeAttenuation),this.blending!==os&&(n.blending=this.blending),this.side!==Mi&&(n.side=this.side),this.vertexColors===!0&&(n.vertexColors=!0),this.opacity<1&&(n.opacity=this.opacity),this.transparent===!0&&(n.transparent=!0),this.blendSrc!==Yc&&(n.blendSrc=this.blendSrc),this.blendDst!==jc&&(n.blendDst=this.blendDst),this.blendEquation!==Er&&(n.blendEquation=this.blendEquation),this.blendSrcAlpha!==null&&(n.blendSrcAlpha=this.blendSrcAlpha),this.blendDstAlpha!==null&&(n.blendDstAlpha=this.blendDstAlpha),this.blendEquationAlpha!==null&&(n.blendEquationAlpha=this.blendEquationAlpha),this.blendColor&&this.blendColor.isColor&&(n.blendColor=this.blendColor.getHex()),this.blendAlpha!==0&&(n.blendAlpha=this.blendAlpha),this.depthFunc!==as&&(n.depthFunc=this.depthFunc),this.depthTest===!1&&(n.depthTest=this.depthTest),this.depthWrite===!1&&(n.depthWrite=this.depthWrite),this.colorWrite===!1&&(n.colorWrite=this.colorWrite),this.stencilWriteMask!==255&&(n.stencilWriteMask=this.stencilWriteMask),this.stencilFunc!==Zu&&(n.stencilFunc=this.stencilFunc),this.stencilRef!==0&&(n.stencilRef=this.stencilRef),this.stencilFuncMask!==255&&(n.stencilFuncMask=this.stencilFuncMask),this.stencilFail!==ss&&(n.stencilFail=this.stencilFail),this.stencilZFail!==ss&&(n.stencilZFail=this.stencilZFail),this.stencilZPass!==ss&&(n.stencilZPass=this.stencilZPass),this.stencilWrite===!0&&(n.stencilWrite=this.stencilWrite),this.rotation!==void 0&&this.rotation!==0&&(n.rotation=this.rotation),this.polygonOffset===!0&&(n.polygonOffset=!0),this.polygonOffsetFactor!==0&&(n.polygonOffsetFactor=this.polygonOffsetFactor),this.polygonOffsetUnits!==0&&(n.polygonOffsetUnits=this.polygonOffsetUnits),this.linewidth!==void 0&&this.linewidth!==1&&(n.linewidth=this.linewidth),this.dashSize!==void 0&&(n.dashSize=this.dashSize),this.gapSize!==void 0&&(n.gapSize=this.gapSize),this.scale!==void 0&&(n.scale=this.scale),this.dithering===!0&&(n.dithering=!0),this.alphaTest>0&&(n.alphaTest=this.alphaTest),this.alphaHash===!0&&(n.alphaHash=!0),this.alphaToCoverage===!0&&(n.alphaToCoverage=!0),this.premultipliedAlpha===!0&&(n.premultipliedAlpha=!0),this.forceSinglePass===!0&&(n.forceSinglePass=!0),this.wireframe===!0&&(n.wireframe=!0),this.wireframeLinewidth>1&&(n.wireframeLinewidth=this.wireframeLinewidth),this.wireframeLinecap!=="round"&&(n.wireframeLinecap=this.wireframeLinecap),this.wireframeLinejoin!=="round"&&(n.wireframeLinejoin=this.wireframeLinejoin),this.flatShading===!0&&(n.flatShading=!0),this.visible===!1&&(n.visible=!1),this.toneMapped===!1&&(n.toneMapped=!1),this.fog===!1&&(n.fog=!1),Object.keys(this.userData).length>0&&(n.userData=this.userData);function r(s){let a=[];for(let l in s){let u=s[l];delete u.metadata,a.push(u)}return a}if(e){let s=r(t.textures),a=r(t.images);s.length>0&&(n.textures=s),a.length>0&&(n.images=a)}return n}clone(){return new this.constructor().copy(this)}copy(t){this.name=t.name,this.blending=t.blending,this.side=t.side,this.vertexColors=t.vertexColors,this.opacity=t.opacity,this.transparent=t.transparent,this.blendSrc=t.blendSrc,this.blendDst=t.blendDst,this.blendEquation=t.blendEquation,this.blendSrcAlpha=t.blendSrcAlpha,this.blendDstAlpha=t.blendDstAlpha,this.blendEquationAlpha=t.blendEquationAlpha,this.blendColor.copy(t.blendColor),this.blendAlpha=t.blendAlpha,this.depthFunc=t.depthFunc,this.depthTest=t.depthTest,this.depthWrite=t.depthWrite,this.stencilWriteMask=t.stencilWriteMask,this.stencilFunc=t.stencilFunc,this.stencilRef=t.stencilRef,this.stencilFuncMask=t.stencilFuncMask,this.stencilFail=t.stencilFail,this.stencilZFail=t.stencilZFail,this.stencilZPass=t.stencilZPass,this.stencilWrite=t.stencilWrite;let e=t.clippingPlanes,n=null;if(e!==null){let r=e.length;n=new Array(r);for(let s=0;s!==r;++s)n[s]=e[s].clone()}return this.clippingPlanes=n,this.clipIntersection=t.clipIntersection,this.clipShadows=t.clipShadows,this.shadowSide=t.shadowSide,this.colorWrite=t.colorWrite,this.precision=t.precision,this.polygonOffset=t.polygonOffset,this.polygonOffsetFactor=t.polygonOffsetFactor,this.polygonOffsetUnits=t.polygonOffsetUnits,this.dithering=t.dithering,this.alphaTest=t.alphaTest,this.alphaHash=t.alphaHash,this.alphaToCoverage=t.alphaToCoverage,this.premultipliedAlpha=t.premultipliedAlpha,this.forceSinglePass=t.forceSinglePass,this.visible=t.visible,this.toneMapped=t.toneMapped,this.userData=JSON.parse(JSON.stringify(t.userData)),this}dispose(){this.dispatchEvent({type:"dispose"})}set needsUpdate(t){t===!0&&this.version++}},Ei=class extends wi{constructor(t){super(),this.isMeshBasicMaterial=!0,this.type="MeshBasicMaterial",this.color=new qt(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Cn,this.combine=Rl,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.color.copy(t.color),this.map=t.map,this.lightMap=t.lightMap,this.lightMapIntensity=t.lightMapIntensity,this.aoMap=t.aoMap,this.aoMapIntensity=t.aoMapIntensity,this.specularMap=t.specularMap,this.alphaMap=t.alphaMap,this.envMap=t.envMap,this.envMapRotation.copy(t.envMapRotation),this.combine=t.combine,this.reflectivity=t.reflectivity,this.refractionRatio=t.refractionRatio,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.wireframeLinecap=t.wireframeLinecap,this.wireframeLinejoin=t.wireframeLinejoin,this.fog=t.fog,this}};var Xe=new K,Dc=new me,F1=0,en=class{constructor(t,e,n=!1){if(Array.isArray(t))throw new TypeError("THREE.BufferAttribute: array should be a Typed Array.");this.isBufferAttribute=!0,Object.defineProperty(this,"id",{value:F1++}),this.name="",this.array=t,this.itemSize=e,this.count=t!==void 0?t.length/e:0,this.normalized=n,this.usage=Ju,this.updateRanges=[],this.gpuType=Ri,this.version=0}onUploadCallback(){}set needsUpdate(t){t===!0&&this.version++}setUsage(t){return this.usage=t,this}addUpdateRange(t,e){this.updateRanges.push({start:t,count:e})}clearUpdateRanges(){this.updateRanges.length=0}copy(t){return this.name=t.name,this.array=new t.array.constructor(t.array),this.itemSize=t.itemSize,this.count=t.count,this.normalized=t.normalized,this.usage=t.usage,this.gpuType=t.gpuType,this}copyAt(t,e,n){t*=this.itemSize,n*=e.itemSize;for(let r=0,s=this.itemSize;r<s;r++)this.array[t+r]=e.array[n+r];return this}copyArray(t){return this.array.set(t),this}applyMatrix3(t){if(this.itemSize===2)for(let e=0,n=this.count;e<n;e++)Dc.fromBufferAttribute(this,e),Dc.applyMatrix3(t),this.setXY(e,Dc.x,Dc.y);else if(this.itemSize===3)for(let e=0,n=this.count;e<n;e++)Xe.fromBufferAttribute(this,e),Xe.applyMatrix3(t),this.setXYZ(e,Xe.x,Xe.y,Xe.z);return this}applyMatrix4(t){for(let e=0,n=this.count;e<n;e++)Xe.fromBufferAttribute(this,e),Xe.applyMatrix4(t),this.setXYZ(e,Xe.x,Xe.y,Xe.z);return this}applyNormalMatrix(t){for(let e=0,n=this.count;e<n;e++)Xe.fromBufferAttribute(this,e),Xe.applyNormalMatrix(t),this.setXYZ(e,Xe.x,Xe.y,Xe.z);return this}transformDirection(t){for(let e=0,n=this.count;e<n;e++)Xe.fromBufferAttribute(this,e),Xe.transformDirection(t),this.setXYZ(e,Xe.x,Xe.y,Xe.z);return this}set(t,e=0){return this.array.set(t,e),this}getComponent(t,e){let n=this.array[t*this.itemSize+e];return this.normalized&&(n=zo(n,this.array)),n}setComponent(t,e,n){return this.normalized&&(n=Ln(n,this.array)),this.array[t*this.itemSize+e]=n,this}getX(t){let e=this.array[t*this.itemSize];return this.normalized&&(e=zo(e,this.array)),e}setX(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize]=e,this}getY(t){let e=this.array[t*this.itemSize+1];return this.normalized&&(e=zo(e,this.array)),e}setY(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize+1]=e,this}getZ(t){let e=this.array[t*this.itemSize+2];return this.normalized&&(e=zo(e,this.array)),e}setZ(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize+2]=e,this}getW(t){let e=this.array[t*this.itemSize+3];return this.normalized&&(e=zo(e,this.array)),e}setW(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize+3]=e,this}setXY(t,e,n){return t*=this.itemSize,this.normalized&&(e=Ln(e,this.array),n=Ln(n,this.array)),this.array[t+0]=e,this.array[t+1]=n,this}setXYZ(t,e,n,r){return t*=this.itemSize,this.normalized&&(e=Ln(e,this.array),n=Ln(n,this.array),r=Ln(r,this.array)),this.array[t+0]=e,this.array[t+1]=n,this.array[t+2]=r,this}setXYZW(t,e,n,r,s){return t*=this.itemSize,this.normalized&&(e=Ln(e,this.array),n=Ln(n,this.array),r=Ln(r,this.array),s=Ln(s,this.array)),this.array[t+0]=e,this.array[t+1]=n,this.array[t+2]=r,this.array[t+3]=s,this}onUpload(t){return this.onUploadCallback=t,this}clone(){return new this.constructor(this.array,this.itemSize).copy(this)}toJSON(){let t={itemSize:this.itemSize,type:this.array.constructor.name,array:Array.from(this.array),normalized:this.normalized};return this.name!==""&&(t.name=this.name),this.usage!==Ju&&(t.usage=this.usage),t}};var ea=class extends en{constructor(t,e,n){super(new Uint16Array(t),e,n)}};var na=class extends en{constructor(t,e,n){super(new Uint32Array(t),e,n)}};var oe=class extends en{constructor(t,e,n){super(new Float32Array(t),e,n)}},L1=0,ri=new Le,Vu=new nn,Xs=new K,$n=new Xi,Wo=new Xi,tn=new K,Ue=class i extends cr{constructor(){super(),this.isBufferGeometry=!0,Object.defineProperty(this,"id",{value:L1++}),this.uuid=Aa(),this.name="",this.type="BufferGeometry",this.index=null,this.indirect=null,this.attributes={},this.morphAttributes={},this.morphTargetsRelative=!1,this.groups=[],this.boundingBox=null,this.boundingSphere=null,this.drawRange={start:0,count:1/0},this.userData={}}getIndex(){return this.index}setIndex(t){return Array.isArray(t)?this.index=new(Af(t)?na:ea)(t,1):this.index=t,this}setIndirect(t){return this.indirect=t,this}getIndirect(){return this.indirect}getAttribute(t){return this.attributes[t]}setAttribute(t,e){return this.attributes[t]=e,this}deleteAttribute(t){return delete this.attributes[t],this}hasAttribute(t){return this.attributes[t]!==void 0}addGroup(t,e,n=0){this.groups.push({start:t,count:e,materialIndex:n})}clearGroups(){this.groups=[]}setDrawRange(t,e){this.drawRange.start=t,this.drawRange.count=e}applyMatrix4(t){let e=this.attributes.position;e!==void 0&&(e.applyMatrix4(t),e.needsUpdate=!0);let n=this.attributes.normal;if(n!==void 0){let s=new _e().getNormalMatrix(t);n.applyNormalMatrix(s),n.needsUpdate=!0}let r=this.attributes.tangent;return r!==void 0&&(r.transformDirection(t),r.needsUpdate=!0),this.boundingBox!==null&&this.computeBoundingBox(),this.boundingSphere!==null&&this.computeBoundingSphere(),this}applyQuaternion(t){return ri.makeRotationFromQuaternion(t),this.applyMatrix4(ri),this}rotateX(t){return ri.makeRotationX(t),this.applyMatrix4(ri),this}rotateY(t){return ri.makeRotationY(t),this.applyMatrix4(ri),this}rotateZ(t){return ri.makeRotationZ(t),this.applyMatrix4(ri),this}translate(t,e,n){return ri.makeTranslation(t,e,n),this.applyMatrix4(ri),this}scale(t,e,n){return ri.makeScale(t,e,n),this.applyMatrix4(ri),this}lookAt(t){return Vu.lookAt(t),Vu.updateMatrix(),this.applyMatrix4(Vu.matrix),this}center(){return this.computeBoundingBox(),this.boundingBox.getCenter(Xs).negate(),this.translate(Xs.x,Xs.y,Xs.z),this}setFromPoints(t){let e=this.getAttribute("position");if(e===void 0){let n=[];for(let r=0,s=t.length;r<s;r++){let a=t[r];n.push(a.x,a.y,a.z||0)}this.setAttribute("position",new oe(n,3))}else{let n=Math.min(t.length,e.count);for(let r=0;r<n;r++){let s=t[r];e.setXYZ(r,s.x,s.y,s.z||0)}t.length>e.count&&console.warn("THREE.BufferGeometry: Buffer size too small for points data. Use .dispose() and create a new geometry."),e.needsUpdate=!0}return this}computeBoundingBox(){this.boundingBox===null&&(this.boundingBox=new Xi);let t=this.attributes.position,e=this.morphAttributes.position;if(t&&t.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingBox(): GLBufferAttribute requires a manual bounding box.",this),this.boundingBox.set(new K(-1/0,-1/0,-1/0),new K(1/0,1/0,1/0));return}if(t!==void 0){if(this.boundingBox.setFromBufferAttribute(t),e)for(let n=0,r=e.length;n<r;n++){let s=e[n];$n.setFromBufferAttribute(s),this.morphTargetsRelative?(tn.addVectors(this.boundingBox.min,$n.min),this.boundingBox.expandByPoint(tn),tn.addVectors(this.boundingBox.max,$n.max),this.boundingBox.expandByPoint(tn)):(this.boundingBox.expandByPoint($n.min),this.boundingBox.expandByPoint($n.max))}}else this.boundingBox.makeEmpty();(isNaN(this.boundingBox.min.x)||isNaN(this.boundingBox.min.y)||isNaN(this.boundingBox.min.z))&&console.error('THREE.BufferGeometry.computeBoundingBox(): Computed min/max have NaN values. The "position" attribute is likely to have NaN values.',this)}computeBoundingSphere(){this.boundingSphere===null&&(this.boundingSphere=new qi);let t=this.attributes.position,e=this.morphAttributes.position;if(t&&t.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingSphere(): GLBufferAttribute requires a manual bounding sphere.",this),this.boundingSphere.set(new K,1/0);return}if(t){let n=this.boundingSphere.center;if($n.setFromBufferAttribute(t),e)for(let s=0,a=e.length;s<a;s++){let l=e[s];Wo.setFromBufferAttribute(l),this.morphTargetsRelative?(tn.addVectors($n.min,Wo.min),$n.expandByPoint(tn),tn.addVectors($n.max,Wo.max),$n.expandByPoint(tn)):($n.expandByPoint(Wo.min),$n.expandByPoint(Wo.max))}$n.getCenter(n);let r=0;for(let s=0,a=t.count;s<a;s++)tn.fromBufferAttribute(t,s),r=Math.max(r,n.distanceToSquared(tn));if(e)for(let s=0,a=e.length;s<a;s++){let l=e[s],u=this.morphTargetsRelative;for(let h=0,d=l.count;h<d;h++)tn.fromBufferAttribute(l,h),u&&(Xs.fromBufferAttribute(t,h),tn.add(Xs)),r=Math.max(r,n.distanceToSquared(tn))}this.boundingSphere.radius=Math.sqrt(r),isNaN(this.boundingSphere.radius)&&console.error('THREE.BufferGeometry.computeBoundingSphere(): Computed radius is NaN. The "position" attribute is likely to have NaN values.',this)}}computeTangents(){let t=this.index,e=this.attributes;if(t===null||e.position===void 0||e.normal===void 0||e.uv===void 0){console.error("THREE.BufferGeometry: .computeTangents() failed. Missing required attributes (index, position, normal or uv)");return}let n=e.position,r=e.normal,s=e.uv;this.hasAttribute("tangent")===!1&&this.setAttribute("tangent",new en(new Float32Array(4*n.count),4));let a=this.getAttribute("tangent"),l=[],u=[];for(let I=0;I<n.count;I++)l[I]=new K,u[I]=new K;let h=new K,d=new K,f=new K,p=new me,g=new me,x=new me,b=new K,y=new K;function _(I,R,P){h.fromBufferAttribute(n,I),d.fromBufferAttribute(n,R),f.fromBufferAttribute(n,P),p.fromBufferAttribute(s,I),g.fromBufferAttribute(s,R),x.fromBufferAttribute(s,P),d.sub(h),f.sub(h),g.sub(p),x.sub(p);let B=1/(g.x*x.y-x.x*g.y);isFinite(B)&&(b.copy(d).multiplyScalar(x.y).addScaledVector(f,-g.y).multiplyScalar(B),y.copy(f).multiplyScalar(g.x).addScaledVector(d,-x.x).multiplyScalar(B),l[I].add(b),l[R].add(b),l[P].add(b),u[I].add(y),u[R].add(y),u[P].add(y))}let w=this.groups;w.length===0&&(w=[{start:0,count:t.count}]);for(let I=0,R=w.length;I<R;++I){let P=w[I],B=P.start,U=P.count;for(let G=B,W=B+U;G<W;G+=3)_(t.getX(G+0),t.getX(G+1),t.getX(G+2))}let E=new K,S=new K,A=new K,C=new K;function L(I){A.fromBufferAttribute(r,I),C.copy(A);let R=l[I];E.copy(R),E.sub(A.multiplyScalar(A.dot(R))).normalize(),S.crossVectors(C,R);let B=S.dot(u[I])<0?-1:1;a.setXYZW(I,E.x,E.y,E.z,B)}for(let I=0,R=w.length;I<R;++I){let P=w[I],B=P.start,U=P.count;for(let G=B,W=B+U;G<W;G+=3)L(t.getX(G+0)),L(t.getX(G+1)),L(t.getX(G+2))}}computeVertexNormals(){let t=this.index,e=this.getAttribute("position");if(e!==void 0){let n=this.getAttribute("normal");if(n===void 0)n=new en(new Float32Array(e.count*3),3),this.setAttribute("normal",n);else for(let p=0,g=n.count;p<g;p++)n.setXYZ(p,0,0,0);let r=new K,s=new K,a=new K,l=new K,u=new K,h=new K,d=new K,f=new K;if(t)for(let p=0,g=t.count;p<g;p+=3){let x=t.getX(p+0),b=t.getX(p+1),y=t.getX(p+2);r.fromBufferAttribute(e,x),s.fromBufferAttribute(e,b),a.fromBufferAttribute(e,y),d.subVectors(a,s),f.subVectors(r,s),d.cross(f),l.fromBufferAttribute(n,x),u.fromBufferAttribute(n,b),h.fromBufferAttribute(n,y),l.add(d),u.add(d),h.add(d),n.setXYZ(x,l.x,l.y,l.z),n.setXYZ(b,u.x,u.y,u.z),n.setXYZ(y,h.x,h.y,h.z)}else for(let p=0,g=e.count;p<g;p+=3)r.fromBufferAttribute(e,p+0),s.fromBufferAttribute(e,p+1),a.fromBufferAttribute(e,p+2),d.subVectors(a,s),f.subVectors(r,s),d.cross(f),n.setXYZ(p+0,d.x,d.y,d.z),n.setXYZ(p+1,d.x,d.y,d.z),n.setXYZ(p+2,d.x,d.y,d.z);this.normalizeNormals(),n.needsUpdate=!0}}normalizeNormals(){let t=this.attributes.normal;for(let e=0,n=t.count;e<n;e++)tn.fromBufferAttribute(t,e),tn.normalize(),t.setXYZ(e,tn.x,tn.y,tn.z)}toNonIndexed(){function t(l,u){let h=l.array,d=l.itemSize,f=l.normalized,p=new h.constructor(u.length*d),g=0,x=0;for(let b=0,y=u.length;b<y;b++){l.isInterleavedBufferAttribute?g=u[b]*l.data.stride+l.offset:g=u[b]*d;for(let _=0;_<d;_++)p[x++]=h[g++]}return new en(p,d,f)}if(this.index===null)return console.warn("THREE.BufferGeometry.toNonIndexed(): BufferGeometry is already non-indexed."),this;let e=new i,n=this.index.array,r=this.attributes;for(let l in r){let u=r[l],h=t(u,n);e.setAttribute(l,h)}let s=this.morphAttributes;for(let l in s){let u=[],h=s[l];for(let d=0,f=h.length;d<f;d++){let p=h[d],g=t(p,n);u.push(g)}e.morphAttributes[l]=u}e.morphTargetsRelative=this.morphTargetsRelative;let a=this.groups;for(let l=0,u=a.length;l<u;l++){let h=a[l];e.addGroup(h.start,h.count,h.materialIndex)}return e}toJSON(){let t={metadata:{version:4.7,type:"BufferGeometry",generator:"BufferGeometry.toJSON"}};if(t.uuid=this.uuid,t.type=this.type,this.name!==""&&(t.name=this.name),Object.keys(this.userData).length>0&&(t.userData=this.userData),this.parameters!==void 0){let u=this.parameters;for(let h in u)u[h]!==void 0&&(t[h]=u[h]);return t}t.data={attributes:{}};let e=this.index;e!==null&&(t.data.index={type:e.array.constructor.name,array:Array.prototype.slice.call(e.array)});let n=this.attributes;for(let u in n){let h=n[u];t.data.attributes[u]=h.toJSON(t.data)}let r={},s=!1;for(let u in this.morphAttributes){let h=this.morphAttributes[u],d=[];for(let f=0,p=h.length;f<p;f++){let g=h[f];d.push(g.toJSON(t.data))}d.length>0&&(r[u]=d,s=!0)}s&&(t.data.morphAttributes=r,t.data.morphTargetsRelative=this.morphTargetsRelative);let a=this.groups;a.length>0&&(t.data.groups=JSON.parse(JSON.stringify(a)));let l=this.boundingSphere;return l!==null&&(t.data.boundingSphere=l.toJSON()),t}clone(){return new this.constructor().copy(this)}copy(t){this.index=null,this.attributes={},this.morphAttributes={},this.groups=[],this.boundingBox=null,this.boundingSphere=null;let e={};this.name=t.name;let n=t.index;n!==null&&this.setIndex(n.clone());let r=t.attributes;for(let h in r){let d=r[h];this.setAttribute(h,d.clone(e))}let s=t.morphAttributes;for(let h in s){let d=[],f=s[h];for(let p=0,g=f.length;p<g;p++)d.push(f[p].clone(e));this.morphAttributes[h]=d}this.morphTargetsRelative=t.morphTargetsRelative;let a=t.groups;for(let h=0,d=a.length;h<d;h++){let f=a[h];this.addGroup(f.start,f.count,f.materialIndex)}let l=t.boundingBox;l!==null&&(this.boundingBox=l.clone());let u=t.boundingSphere;return u!==null&&(this.boundingSphere=u.clone()),this.drawRange.start=t.drawRange.start,this.drawRange.count=t.drawRange.count,this.userData=t.userData,this}dispose(){this.dispatchEvent({type:"dispose"})}},em=new Le,is=new Qs,Fc=new qi,nm=new K,Lc=new K,Uc=new K,Nc=new K,Hu=new K,Oc=new K,im=new K,kc=new K,Ie=class extends nn{constructor(t=new Ue,e=new Ei){super(),this.isMesh=!0,this.type="Mesh",this.geometry=t,this.material=e,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.count=1,this.updateMorphTargets()}copy(t,e){return super.copy(t,e),t.morphTargetInfluences!==void 0&&(this.morphTargetInfluences=t.morphTargetInfluences.slice()),t.morphTargetDictionary!==void 0&&(this.morphTargetDictionary=Object.assign({},t.morphTargetDictionary)),this.material=Array.isArray(t.material)?t.material.slice():t.material,this.geometry=t.geometry,this}updateMorphTargets(){let e=this.geometry.morphAttributes,n=Object.keys(e);if(n.length>0){let r=e[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let s=0,a=r.length;s<a;s++){let l=r[s].name||String(s);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=s}}}}getVertexPosition(t,e){let n=this.geometry,r=n.attributes.position,s=n.morphAttributes.position,a=n.morphTargetsRelative;e.fromBufferAttribute(r,t);let l=this.morphTargetInfluences;if(s&&l){Oc.set(0,0,0);for(let u=0,h=s.length;u<h;u++){let d=l[u],f=s[u];d!==0&&(Hu.fromBufferAttribute(f,t),a?Oc.addScaledVector(Hu,d):Oc.addScaledVector(Hu.sub(e),d))}e.add(Oc)}return e}raycast(t,e){let n=this.geometry,r=this.material,s=this.matrixWorld;r!==void 0&&(n.boundingSphere===null&&n.computeBoundingSphere(),Fc.copy(n.boundingSphere),Fc.applyMatrix4(s),is.copy(t.ray).recast(t.near),!(Fc.containsPoint(is.origin)===!1&&(is.intersectSphere(Fc,nm)===null||is.origin.distanceToSquared(nm)>(t.far-t.near)**2))&&(em.copy(s).invert(),is.copy(t.ray).applyMatrix4(em),!(n.boundingBox!==null&&is.intersectsBox(n.boundingBox)===!1)&&this._computeIntersections(t,e,is)))}_computeIntersections(t,e,n){let r,s=this.geometry,a=this.material,l=s.index,u=s.attributes.position,h=s.attributes.uv,d=s.attributes.uv1,f=s.attributes.normal,p=s.groups,g=s.drawRange;if(l!==null)if(Array.isArray(a))for(let x=0,b=p.length;x<b;x++){let y=p[x],_=a[y.materialIndex],w=Math.max(y.start,g.start),E=Math.min(l.count,Math.min(y.start+y.count,g.start+g.count));for(let S=w,A=E;S<A;S+=3){let C=l.getX(S),L=l.getX(S+1),I=l.getX(S+2);r=Bc(this,_,t,n,h,d,f,C,L,I),r&&(r.faceIndex=Math.floor(S/3),r.face.materialIndex=y.materialIndex,e.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(l.count,g.start+g.count);for(let y=x,_=b;y<_;y+=3){let w=l.getX(y),E=l.getX(y+1),S=l.getX(y+2);r=Bc(this,a,t,n,h,d,f,w,E,S),r&&(r.faceIndex=Math.floor(y/3),e.push(r))}}else if(u!==void 0)if(Array.isArray(a))for(let x=0,b=p.length;x<b;x++){let y=p[x],_=a[y.materialIndex],w=Math.max(y.start,g.start),E=Math.min(u.count,Math.min(y.start+y.count,g.start+g.count));for(let S=w,A=E;S<A;S+=3){let C=S,L=S+1,I=S+2;r=Bc(this,_,t,n,h,d,f,C,L,I),r&&(r.faceIndex=Math.floor(S/3),r.face.materialIndex=y.materialIndex,e.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(u.count,g.start+g.count);for(let y=x,_=b;y<_;y+=3){let w=y,E=y+1,S=y+2;r=Bc(this,a,t,n,h,d,f,w,E,S),r&&(r.faceIndex=Math.floor(y/3),e.push(r))}}}};function U1(i,t,e,n,r,s,a,l){let u;if(t.side===fn?u=n.intersectTriangle(a,s,r,!0,l):u=n.intersectTriangle(r,s,a,t.side===Mi,l),u===null)return null;kc.copy(l),kc.applyMatrix4(i.matrixWorld);let h=e.ray.origin.distanceTo(kc);return h<e.near||h>e.far?null:{distance:h,point:kc.clone(),object:i}}function Bc(i,t,e,n,r,s,a,l,u,h){i.getVertexPosition(l,Lc),i.getVertexPosition(u,Uc),i.getVertexPosition(h,Nc);let d=U1(i,t,e,n,Lc,Uc,Nc,im);if(d){let f=new K;Mr.getBarycoord(im,Lc,Uc,Nc,f),r&&(d.uv=Mr.getInterpolatedAttribute(r,l,u,h,f,new me)),s&&(d.uv1=Mr.getInterpolatedAttribute(s,l,u,h,f,new me)),a&&(d.normal=Mr.getInterpolatedAttribute(a,l,u,h,f,new K),d.normal.dot(n.direction)>0&&d.normal.multiplyScalar(-1));let p={a:l,b:u,c:h,normal:new K,materialIndex:0};Mr.getNormal(Lc,Uc,Nc,p.normal),d.face=p,d.barycoord=f}return d}var Ar=class i extends Ue{constructor(t=1,e=1,n=1,r=1,s=1,a=1){super(),this.type="BoxGeometry",this.parameters={width:t,height:e,depth:n,widthSegments:r,heightSegments:s,depthSegments:a};let l=this;r=Math.floor(r),s=Math.floor(s),a=Math.floor(a);let u=[],h=[],d=[],f=[],p=0,g=0;x("z","y","x",-1,-1,n,e,t,a,s,0),x("z","y","x",1,-1,n,e,-t,a,s,1),x("x","z","y",1,1,t,n,e,r,a,2),x("x","z","y",1,-1,t,n,-e,r,a,3),x("x","y","z",1,-1,t,e,n,r,s,4),x("x","y","z",-1,-1,t,e,-n,r,s,5),this.setIndex(u),this.setAttribute("position",new oe(h,3)),this.setAttribute("normal",new oe(d,3)),this.setAttribute("uv",new oe(f,2));function x(b,y,_,w,E,S,A,C,L,I,R){let P=S/L,B=A/I,U=S/2,G=A/2,W=C/2,$=L+1,q=I+1,Y=0,X=0,j=new K;for(let et=0;et<q;et++){let yt=et*B-G;for(let Ut=0;Ut<$;Ut++){let pt=Ut*P-U;j[b]=pt*w,j[y]=yt*E,j[_]=W,h.push(j.x,j.y,j.z),j[b]=0,j[y]=0,j[_]=C>0?1:-1,d.push(j.x,j.y,j.z),f.push(Ut/L),f.push(1-et/I),Y+=1}}for(let et=0;et<I;et++)for(let yt=0;yt<L;yt++){let Ut=p+yt+$*et,pt=p+yt+$*(et+1),It=p+(yt+1)+$*(et+1),Ot=p+(yt+1)+$*et;u.push(Ut,pt,Ot),u.push(pt,It,Ot),X+=6}l.addGroup(g,X,R),g+=X,p+=Y}}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.width,t.height,t.depth,t.widthSegments,t.heightSegments,t.depthSegments)}};function ds(i){let t={};for(let e in i){t[e]={};for(let n in i[e]){let r=i[e][n];r&&(r.isColor||r.isMatrix3||r.isMatrix4||r.isVector2||r.isVector3||r.isVector4||r.isTexture||r.isQuaternion)?r.isRenderTargetTexture?(console.warn("UniformsUtils: Textures of render targets cannot be cloned via cloneUniforms() or mergeUniforms()."),t[e][n]=null):t[e][n]=r.clone():Array.isArray(r)?t[e][n]=r.slice():t[e][n]=r}}return t}function bn(i){let t={};for(let e=0;e<i.length;e++){let n=ds(i[e]);for(let r in n)t[r]=n[r]}return t}function N1(i){let t=[];for(let e=0;e<i.length;e++)t.push(i[e].clone());return t}function Cf(i){let t=i.getRenderTarget();return t===null?i.outputColorSpace:t.isXRRenderTarget===!0?t.texture.colorSpace:Ae.workingColorSpace}var ag={clone:ds,merge:bn},O1=`void main() {
	gl_Position = projectionMatrix * modelViewMatrix * vec4( position, 1.0 );
}`,k1=`void main() {
	gl_FragColor = vec4( 1.0, 0.0, 0.0, 1.0 );
}`,Ti=class extends wi{constructor(t){super(),this.isShaderMaterial=!0,this.type="ShaderMaterial",this.defines={},this.uniforms={},this.uniformsGroups=[],this.vertexShader=O1,this.fragmentShader=k1,this.linewidth=1,this.wireframe=!1,this.wireframeLinewidth=1,this.fog=!1,this.lights=!1,this.clipping=!1,this.forceSinglePass=!0,this.extensions={clipCullDistance:!1,multiDraw:!1},this.defaultAttributeValues={color:[1,1,1],uv:[0,0],uv1:[0,0]},this.index0AttributeName=void 0,this.uniformsNeedUpdate=!1,this.glslVersion=null,t!==void 0&&this.setValues(t)}copy(t){return super.copy(t),this.fragmentShader=t.fragmentShader,this.vertexShader=t.vertexShader,this.uniforms=ds(t.uniforms),this.uniformsGroups=N1(t.uniformsGroups),this.defines=Object.assign({},t.defines),this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.fog=t.fog,this.lights=t.lights,this.clipping=t.clipping,this.extensions=Object.assign({},t.extensions),this.glslVersion=t.glslVersion,this}toJSON(t){let e=super.toJSON(t);e.glslVersion=this.glslVersion,e.uniforms={};for(let r in this.uniforms){let a=this.uniforms[r].value;a&&a.isTexture?e.uniforms[r]={type:"t",value:a.toJSON(t).uuid}:a&&a.isColor?e.uniforms[r]={type:"c",value:a.getHex()}:a&&a.isVector2?e.uniforms[r]={type:"v2",value:a.toArray()}:a&&a.isVector3?e.uniforms[r]={type:"v3",value:a.toArray()}:a&&a.isVector4?e.uniforms[r]={type:"v4",value:a.toArray()}:a&&a.isMatrix3?e.uniforms[r]={type:"m3",value:a.toArray()}:a&&a.isMatrix4?e.uniforms[r]={type:"m4",value:a.toArray()}:e.uniforms[r]={value:a}}Object.keys(this.defines).length>0&&(e.defines=this.defines),e.vertexShader=this.vertexShader,e.fragmentShader=this.fragmentShader,e.lights=this.lights,e.clipping=this.clipping;let n={};for(let r in this.extensions)this.extensions[r]===!0&&(n[r]=!0);return Object.keys(n).length>0&&(e.extensions=n),e}},ia=class extends nn{constructor(){super(),this.isCamera=!0,this.type="Camera",this.matrixWorldInverse=new Le,this.projectionMatrix=new Le,this.projectionMatrixInverse=new Le,this.coordinateSystem=bi,this._reversedDepth=!1}get reversedDepth(){return this._reversedDepth}copy(t,e){return super.copy(t,e),this.matrixWorldInverse.copy(t.matrixWorldInverse),this.projectionMatrix.copy(t.projectionMatrix),this.projectionMatrixInverse.copy(t.projectionMatrixInverse),this.coordinateSystem=t.coordinateSystem,this}getWorldDirection(t){return super.getWorldDirection(t).negate()}updateMatrixWorld(t){super.updateMatrixWorld(t),this.matrixWorldInverse.copy(this.matrixWorld).invert()}updateWorldMatrix(t,e){super.updateWorldMatrix(t,e),this.matrixWorldInverse.copy(this.matrixWorld).invert()}clone(){return new this.constructor().copy(this)}},Sr=new K,rm=new me,sm=new me,En=class extends ia{constructor(t=50,e=1,n=.1,r=2e3){super(),this.isPerspectiveCamera=!0,this.type="PerspectiveCamera",this.fov=t,this.zoom=1,this.near=n,this.far=r,this.focus=10,this.aspect=e,this.view=null,this.filmGauge=35,this.filmOffset=0,this.updateProjectionMatrix()}copy(t,e){return super.copy(t,e),this.fov=t.fov,this.zoom=t.zoom,this.near=t.near,this.far=t.far,this.focus=t.focus,this.aspect=t.aspect,this.view=t.view===null?null:Object.assign({},t.view),this.filmGauge=t.filmGauge,this.filmOffset=t.filmOffset,this}setFocalLength(t){let e=.5*this.getFilmHeight()/t;this.fov=Kc*2*Math.atan(e),this.updateProjectionMatrix()}getFocalLength(){let t=Math.tan(bu*.5*this.fov);return .5*this.getFilmHeight()/t}getEffectiveFOV(){return Kc*2*Math.atan(Math.tan(bu*.5*this.fov)/this.zoom)}getFilmWidth(){return this.filmGauge*Math.min(this.aspect,1)}getFilmHeight(){return this.filmGauge/Math.max(this.aspect,1)}getViewBounds(t,e,n){Sr.set(-1,-1,.5).applyMatrix4(this.projectionMatrixInverse),e.set(Sr.x,Sr.y).multiplyScalar(-t/Sr.z),Sr.set(1,1,.5).applyMatrix4(this.projectionMatrixInverse),n.set(Sr.x,Sr.y).multiplyScalar(-t/Sr.z)}getViewSize(t,e){return this.getViewBounds(t,rm,sm),e.subVectors(sm,rm)}setViewOffset(t,e,n,r,s,a){this.aspect=t/e,this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=t,this.view.fullHeight=e,this.view.offsetX=n,this.view.offsetY=r,this.view.width=s,this.view.height=a,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let t=this.near,e=t*Math.tan(bu*.5*this.fov)/this.zoom,n=2*e,r=this.aspect*n,s=-.5*r,a=this.view;if(this.view!==null&&this.view.enabled){let u=a.fullWidth,h=a.fullHeight;s+=a.offsetX*r/u,e-=a.offsetY*n/h,r*=a.width/u,n*=a.height/h}let l=this.filmOffset;l!==0&&(s+=t*l/this.getFilmWidth()),this.projectionMatrix.makePerspective(s,s+r,e,e-n,t,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(t){let e=super.toJSON(t);return e.object.fov=this.fov,e.object.zoom=this.zoom,e.object.near=this.near,e.object.far=this.far,e.object.focus=this.focus,e.object.aspect=this.aspect,this.view!==null&&(e.object.view=Object.assign({},this.view)),e.object.filmGauge=this.filmGauge,e.object.filmOffset=this.filmOffset,e}},qs=-90,$s=1,nl=class extends nn{constructor(t,e,n){super(),this.type="CubeCamera",this.renderTarget=n,this.coordinateSystem=null,this.activeMipmapLevel=0;let r=new En(qs,$s,t,e);r.layers=this.layers,this.add(r);let s=new En(qs,$s,t,e);s.layers=this.layers,this.add(s);let a=new En(qs,$s,t,e);a.layers=this.layers,this.add(a);let l=new En(qs,$s,t,e);l.layers=this.layers,this.add(l);let u=new En(qs,$s,t,e);u.layers=this.layers,this.add(u);let h=new En(qs,$s,t,e);h.layers=this.layers,this.add(h)}updateCoordinateSystem(){let t=this.coordinateSystem,e=this.children.concat(),[n,r,s,a,l,u]=e;for(let h of e)this.remove(h);if(t===bi)n.up.set(0,1,0),n.lookAt(1,0,0),r.up.set(0,1,0),r.lookAt(-1,0,0),s.up.set(0,0,-1),s.lookAt(0,1,0),a.up.set(0,0,1),a.lookAt(0,-1,0),l.up.set(0,1,0),l.lookAt(0,0,1),u.up.set(0,1,0),u.lookAt(0,0,-1);else if(t===Jo)n.up.set(0,-1,0),n.lookAt(-1,0,0),r.up.set(0,-1,0),r.lookAt(1,0,0),s.up.set(0,0,1),s.lookAt(0,1,0),a.up.set(0,0,-1),a.lookAt(0,-1,0),l.up.set(0,-1,0),l.lookAt(0,0,1),u.up.set(0,-1,0),u.lookAt(0,0,-1);else throw new Error("THREE.CubeCamera.updateCoordinateSystem(): Invalid coordinate system: "+t);for(let h of e)this.add(h),h.updateMatrixWorld()}update(t,e){this.parent===null&&this.updateMatrixWorld();let{renderTarget:n,activeMipmapLevel:r}=this;this.coordinateSystem!==t.coordinateSystem&&(this.coordinateSystem=t.coordinateSystem,this.updateCoordinateSystem());let[s,a,l,u,h,d]=this.children,f=t.getRenderTarget(),p=t.getActiveCubeFace(),g=t.getActiveMipmapLevel(),x=t.xr.enabled;t.xr.enabled=!1;let b=n.texture.generateMipmaps;n.texture.generateMipmaps=!1,t.setRenderTarget(n,0,r),t.render(e,s),t.setRenderTarget(n,1,r),t.render(e,a),t.setRenderTarget(n,2,r),t.render(e,l),t.setRenderTarget(n,3,r),t.render(e,u),t.setRenderTarget(n,4,r),t.render(e,h),n.texture.generateMipmaps=b,t.setRenderTarget(n,5,r),t.render(e,d),t.setRenderTarget(f,p,g),t.xr.enabled=x,n.texture.needsPMREMUpdate=!0}},ra=class extends An{constructor(t=[],e=us,n,r,s,a,l,u,h,d){super(t,e,n,r,s,a,l,u,h,d),this.isCubeTexture=!0,this.flipY=!1}get images(){return this.image}set images(t){this.image=t}},il=class extends Wi{constructor(t=1,e={}){super(t,t,e),this.isWebGLCubeRenderTarget=!0;let n={width:t,height:t,depth:1},r=[n,n,n,n,n,n];this.texture=new ra(r),this._setTextureOptions(e),this.texture.isRenderTargetTexture=!0}fromEquirectangularTexture(t,e){this.texture.type=e.type,this.texture.colorSpace=e.colorSpace,this.texture.generateMipmaps=e.generateMipmaps,this.texture.minFilter=e.minFilter,this.texture.magFilter=e.magFilter;let n={uniforms:{tEquirect:{value:null}},vertexShader:`

				varying vec3 vWorldDirection;

				vec3 transformDirection( in vec3 dir, in mat4 matrix ) {

					return normalize( ( matrix * vec4( dir, 0.0 ) ).xyz );

				}

				void main() {

					vWorldDirection = transformDirection( position, modelMatrix );

					#include <begin_vertex>
					#include <project_vertex>

				}
			`,fragmentShader:`

				uniform sampler2D tEquirect;

				varying vec3 vWorldDirection;

				#include <common>

				void main() {

					vec3 direction = normalize( vWorldDirection );

					vec2 sampleUV = equirectUv( direction );

					gl_FragColor = texture2D( tEquirect, sampleUV );

				}
			`},r=new Ar(5,5,5),s=new Ti({name:"CubemapFromEquirect",uniforms:ds(n.uniforms),vertexShader:n.vertexShader,fragmentShader:n.fragmentShader,side:fn,blending:lr});s.uniforms.tEquirect.value=e;let a=new Ie(r,s),l=e.minFilter;return e.minFilter===oi&&(e.minFilter=Tn),new nl(1,10,this).update(t,a),e.minFilter=l,a.geometry.dispose(),a.material.dispose(),this}clear(t,e=!0,n=!0,r=!0){let s=t.getRenderTarget();for(let a=0;a<6;a++)t.setRenderTarget(this,a),t.clear(e,n,r);t.setRenderTarget(s)}},Si=class extends nn{constructor(){super(),this.isGroup=!0,this.type="Group"}},B1={type:"move"},to=class{constructor(){this._targetRay=null,this._grip=null,this._hand=null}getHandSpace(){return this._hand===null&&(this._hand=new Si,this._hand.matrixAutoUpdate=!1,this._hand.visible=!1,this._hand.joints={},this._hand.inputState={pinching:!1}),this._hand}getTargetRaySpace(){return this._targetRay===null&&(this._targetRay=new Si,this._targetRay.matrixAutoUpdate=!1,this._targetRay.visible=!1,this._targetRay.hasLinearVelocity=!1,this._targetRay.linearVelocity=new K,this._targetRay.hasAngularVelocity=!1,this._targetRay.angularVelocity=new K),this._targetRay}getGripSpace(){return this._grip===null&&(this._grip=new Si,this._grip.matrixAutoUpdate=!1,this._grip.visible=!1,this._grip.hasLinearVelocity=!1,this._grip.linearVelocity=new K,this._grip.hasAngularVelocity=!1,this._grip.angularVelocity=new K),this._grip}dispatchEvent(t){return this._targetRay!==null&&this._targetRay.dispatchEvent(t),this._grip!==null&&this._grip.dispatchEvent(t),this._hand!==null&&this._hand.dispatchEvent(t),this}connect(t){if(t&&t.hand){let e=this._hand;if(e)for(let n of t.hand.values())this._getHandJoint(e,n)}return this.dispatchEvent({type:"connected",data:t}),this}disconnect(t){return this.dispatchEvent({type:"disconnected",data:t}),this._targetRay!==null&&(this._targetRay.visible=!1),this._grip!==null&&(this._grip.visible=!1),this._hand!==null&&(this._hand.visible=!1),this}update(t,e,n){let r=null,s=null,a=null,l=this._targetRay,u=this._grip,h=this._hand;if(t&&e.session.visibilityState!=="visible-blurred"){if(h&&t.hand){a=!0;for(let b of t.hand.values()){let y=e.getJointPose(b,n),_=this._getHandJoint(h,b);y!==null&&(_.matrix.fromArray(y.transform.matrix),_.matrix.decompose(_.position,_.rotation,_.scale),_.matrixWorldNeedsUpdate=!0,_.jointRadius=y.radius),_.visible=y!==null}let d=h.joints["index-finger-tip"],f=h.joints["thumb-tip"],p=d.position.distanceTo(f.position),g=.02,x=.005;h.inputState.pinching&&p>g+x?(h.inputState.pinching=!1,this.dispatchEvent({type:"pinchend",handedness:t.handedness,target:this})):!h.inputState.pinching&&p<=g-x&&(h.inputState.pinching=!0,this.dispatchEvent({type:"pinchstart",handedness:t.handedness,target:this}))}else u!==null&&t.gripSpace&&(s=e.getPose(t.gripSpace,n),s!==null&&(u.matrix.fromArray(s.transform.matrix),u.matrix.decompose(u.position,u.rotation,u.scale),u.matrixWorldNeedsUpdate=!0,s.linearVelocity?(u.hasLinearVelocity=!0,u.linearVelocity.copy(s.linearVelocity)):u.hasLinearVelocity=!1,s.angularVelocity?(u.hasAngularVelocity=!0,u.angularVelocity.copy(s.angularVelocity)):u.hasAngularVelocity=!1));l!==null&&(r=e.getPose(t.targetRaySpace,n),r===null&&s!==null&&(r=s),r!==null&&(l.matrix.fromArray(r.transform.matrix),l.matrix.decompose(l.position,l.rotation,l.scale),l.matrixWorldNeedsUpdate=!0,r.linearVelocity?(l.hasLinearVelocity=!0,l.linearVelocity.copy(r.linearVelocity)):l.hasLinearVelocity=!1,r.angularVelocity?(l.hasAngularVelocity=!0,l.angularVelocity.copy(r.angularVelocity)):l.hasAngularVelocity=!1,this.dispatchEvent(B1)))}return l!==null&&(l.visible=r!==null),u!==null&&(u.visible=s!==null),h!==null&&(h.visible=a!==null),this}_getHandJoint(t,e){if(t.joints[e.jointName]===void 0){let n=new Si;n.matrixAutoUpdate=!1,n.visible=!1,t.joints[e.jointName]=n,t.add(n)}return t.joints[e.jointName]}},sa=class i{constructor(t,e=25e-5){this.isFogExp2=!0,this.name="",this.color=new qt(t),this.density=e}clone(){return new i(this.color,this.density)}toJSON(){return{type:"FogExp2",name:this.name,color:this.color.getHex(),density:this.density}}};var Ku=class extends nn{constructor(){super(),this.isScene=!0,this.type="Scene",this.background=null,this.environment=null,this.fog=null,this.backgroundBlurriness=0,this.backgroundIntensity=1,this.backgroundRotation=new Cn,this.environmentIntensity=1,this.environmentRotation=new Cn,this.overrideMaterial=null,typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}copy(t,e){return super.copy(t,e),t.background!==null&&(this.background=t.background.clone()),t.environment!==null&&(this.environment=t.environment.clone()),t.fog!==null&&(this.fog=t.fog.clone()),this.backgroundBlurriness=t.backgroundBlurriness,this.backgroundIntensity=t.backgroundIntensity,this.backgroundRotation.copy(t.backgroundRotation),this.environmentIntensity=t.environmentIntensity,this.environmentRotation.copy(t.environmentRotation),t.overrideMaterial!==null&&(this.overrideMaterial=t.overrideMaterial.clone()),this.matrixAutoUpdate=t.matrixAutoUpdate,this}toJSON(t){let e=super.toJSON(t);return this.fog!==null&&(e.object.fog=this.fog.toJSON()),this.backgroundBlurriness>0&&(e.object.backgroundBlurriness=this.backgroundBlurriness),this.backgroundIntensity!==1&&(e.object.backgroundIntensity=this.backgroundIntensity),e.object.backgroundRotation=this.backgroundRotation.toArray(),this.environmentIntensity!==1&&(e.object.environmentIntensity=this.environmentIntensity),e.object.environmentRotation=this.environmentRotation.toArray(),e}};var Cr=class extends An{constructor(t=null,e=1,n=1,r,s,a,l,u,h=Un,d=Un,f,p){super(null,a,l,u,h,d,r,s,f,p),this.isDataTexture=!0,this.image={data:t,width:e,height:n},this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var oa=class extends en{constructor(t,e,n,r=1){super(t,e,n),this.isInstancedBufferAttribute=!0,this.meshPerAttribute=r}copy(t){return super.copy(t),this.meshPerAttribute=t.meshPerAttribute,this}toJSON(){let t=super.toJSON();return t.meshPerAttribute=this.meshPerAttribute,t.isInstancedBufferAttribute=!0,t}},Ys=new Le,om=new Le,zc=[],am=new Xi,z1=new Le,Xo=new Ie,qo=new qi,aa=class extends Ie{constructor(t,e,n){super(t,e),this.isInstancedMesh=!0,this.instanceMatrix=new oa(new Float32Array(n*16),16),this.instanceColor=null,this.morphTexture=null,this.count=n,this.boundingBox=null,this.boundingSphere=null;for(let r=0;r<n;r++)this.setMatrixAt(r,z1)}computeBoundingBox(){let t=this.geometry,e=this.count;this.boundingBox===null&&(this.boundingBox=new Xi),t.boundingBox===null&&t.computeBoundingBox(),this.boundingBox.makeEmpty();for(let n=0;n<e;n++)this.getMatrixAt(n,Ys),am.copy(t.boundingBox).applyMatrix4(Ys),this.boundingBox.union(am)}computeBoundingSphere(){let t=this.geometry,e=this.count;this.boundingSphere===null&&(this.boundingSphere=new qi),t.boundingSphere===null&&t.computeBoundingSphere(),this.boundingSphere.makeEmpty();for(let n=0;n<e;n++)this.getMatrixAt(n,Ys),qo.copy(t.boundingSphere).applyMatrix4(Ys),this.boundingSphere.union(qo)}copy(t,e){return super.copy(t,e),this.instanceMatrix.copy(t.instanceMatrix),t.morphTexture!==null&&(this.morphTexture=t.morphTexture.clone()),t.instanceColor!==null&&(this.instanceColor=t.instanceColor.clone()),this.count=t.count,t.boundingBox!==null&&(this.boundingBox=t.boundingBox.clone()),t.boundingSphere!==null&&(this.boundingSphere=t.boundingSphere.clone()),this}getColorAt(t,e){e.fromArray(this.instanceColor.array,t*3)}getMatrixAt(t,e){e.fromArray(this.instanceMatrix.array,t*16)}getMorphAt(t,e){let n=e.morphTargetInfluences,r=this.morphTexture.source.data.data,s=n.length+1,a=t*s+1;for(let l=0;l<n.length;l++)n[l]=r[a+l]}raycast(t,e){let n=this.matrixWorld,r=this.count;if(Xo.geometry=this.geometry,Xo.material=this.material,Xo.material!==void 0&&(this.boundingSphere===null&&this.computeBoundingSphere(),qo.copy(this.boundingSphere),qo.applyMatrix4(n),t.ray.intersectsSphere(qo)!==!1))for(let s=0;s<r;s++){this.getMatrixAt(s,Ys),om.multiplyMatrices(n,Ys),Xo.matrixWorld=om,Xo.raycast(t,zc);for(let a=0,l=zc.length;a<l;a++){let u=zc[a];u.instanceId=s,u.object=this,e.push(u)}zc.length=0}}setColorAt(t,e){this.instanceColor===null&&(this.instanceColor=new oa(new Float32Array(this.instanceMatrix.count*3).fill(1),3)),e.toArray(this.instanceColor.array,t*3)}setMatrixAt(t,e){e.toArray(this.instanceMatrix.array,t*16)}setMorphAt(t,e){let n=e.morphTargetInfluences,r=n.length+1;this.morphTexture===null&&(this.morphTexture=new Cr(new Float32Array(r*this.count),r,this.count,Nl,Ri));let s=this.morphTexture.source.data.data,a=0;for(let h=0;h<n.length;h++)a+=n[h];let l=this.geometry.morphTargetsRelative?1:1-a,u=r*t;s[u]=l,s.set(n,u+1)}updateMorphTargets(){}dispose(){this.dispatchEvent({type:"dispose"}),this.morphTexture!==null&&(this.morphTexture.dispose(),this.morphTexture=null)}},Gu=new K,V1=new K,H1=new _e,Gi=class{constructor(t=new K(1,0,0),e=0){this.isPlane=!0,this.normal=t,this.constant=e}set(t,e){return this.normal.copy(t),this.constant=e,this}setComponents(t,e,n,r){return this.normal.set(t,e,n),this.constant=r,this}setFromNormalAndCoplanarPoint(t,e){return this.normal.copy(t),this.constant=-e.dot(this.normal),this}setFromCoplanarPoints(t,e,n){let r=Gu.subVectors(n,e).cross(V1.subVectors(t,e)).normalize();return this.setFromNormalAndCoplanarPoint(r,t),this}copy(t){return this.normal.copy(t.normal),this.constant=t.constant,this}normalize(){let t=1/this.normal.length();return this.normal.multiplyScalar(t),this.constant*=t,this}negate(){return this.constant*=-1,this.normal.negate(),this}distanceToPoint(t){return this.normal.dot(t)+this.constant}distanceToSphere(t){return this.distanceToPoint(t.center)-t.radius}projectPoint(t,e){return e.copy(t).addScaledVector(this.normal,-this.distanceToPoint(t))}intersectLine(t,e){let n=t.delta(Gu),r=this.normal.dot(n);if(r===0)return this.distanceToPoint(t.start)===0?e.copy(t.start):null;let s=-(t.start.dot(this.normal)+this.constant)/r;return s<0||s>1?null:e.copy(t.start).addScaledVector(n,s)}intersectsLine(t){let e=this.distanceToPoint(t.start),n=this.distanceToPoint(t.end);return e<0&&n>0||n<0&&e>0}intersectsBox(t){return t.intersectsPlane(this)}intersectsSphere(t){return t.intersectsPlane(this)}coplanarPoint(t){return t.copy(this.normal).multiplyScalar(-this.constant)}applyMatrix4(t,e){let n=e||H1.getNormalMatrix(t),r=this.coplanarPoint(Gu).applyMatrix4(t),s=this.normal.applyMatrix3(n).normalize();return this.constant=-r.dot(s),this}translate(t){return this.constant-=t.dot(this.normal),this}equals(t){return t.normal.equals(this.normal)&&t.constant===this.constant}clone(){return new this.constructor().copy(this)}},rs=new qi,G1=new me(.5,.5),Vc=new K,eo=class{constructor(t=new Gi,e=new Gi,n=new Gi,r=new Gi,s=new Gi,a=new Gi){this.planes=[t,e,n,r,s,a]}set(t,e,n,r,s,a){let l=this.planes;return l[0].copy(t),l[1].copy(e),l[2].copy(n),l[3].copy(r),l[4].copy(s),l[5].copy(a),this}copy(t){let e=this.planes;for(let n=0;n<6;n++)e[n].copy(t.planes[n]);return this}setFromProjectionMatrix(t,e=bi,n=!1){let r=this.planes,s=t.elements,a=s[0],l=s[1],u=s[2],h=s[3],d=s[4],f=s[5],p=s[6],g=s[7],x=s[8],b=s[9],y=s[10],_=s[11],w=s[12],E=s[13],S=s[14],A=s[15];if(r[0].setComponents(h-a,g-d,_-x,A-w).normalize(),r[1].setComponents(h+a,g+d,_+x,A+w).normalize(),r[2].setComponents(h+l,g+f,_+b,A+E).normalize(),r[3].setComponents(h-l,g-f,_-b,A-E).normalize(),n)r[4].setComponents(u,p,y,S).normalize(),r[5].setComponents(h-u,g-p,_-y,A-S).normalize();else if(r[4].setComponents(h-u,g-p,_-y,A-S).normalize(),e===bi)r[5].setComponents(h+u,g+p,_+y,A+S).normalize();else if(e===Jo)r[5].setComponents(u,p,y,S).normalize();else throw new Error("THREE.Frustum.setFromProjectionMatrix(): Invalid coordinate system: "+e);return this}intersectsObject(t){if(t.boundingSphere!==void 0)t.boundingSphere===null&&t.computeBoundingSphere(),rs.copy(t.boundingSphere).applyMatrix4(t.matrixWorld);else{let e=t.geometry;e.boundingSphere===null&&e.computeBoundingSphere(),rs.copy(e.boundingSphere).applyMatrix4(t.matrixWorld)}return this.intersectsSphere(rs)}intersectsSprite(t){rs.center.set(0,0,0);let e=G1.distanceTo(t.center);return rs.radius=.7071067811865476+e,rs.applyMatrix4(t.matrixWorld),this.intersectsSphere(rs)}intersectsSphere(t){let e=this.planes,n=t.center,r=-t.radius;for(let s=0;s<6;s++)if(e[s].distanceToPoint(n)<r)return!1;return!0}intersectsBox(t){let e=this.planes;for(let n=0;n<6;n++){let r=e[n];if(Vc.x=r.normal.x>0?t.max.x:t.min.x,Vc.y=r.normal.y>0?t.max.y:t.min.y,Vc.z=r.normal.z>0?t.max.z:t.min.z,r.distanceToPoint(Vc)<0)return!1}return!0}containsPoint(t){let e=this.planes;for(let n=0;n<6;n++)if(e[n].distanceToPoint(t)<0)return!1;return!0}clone(){return new this.constructor().copy(this)}};var ca=class extends wi{constructor(t){super(),this.isLineBasicMaterial=!0,this.type="LineBasicMaterial",this.color=new qt(16777215),this.map=null,this.linewidth=1,this.linecap="round",this.linejoin="round",this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.color.copy(t.color),this.map=t.map,this.linewidth=t.linewidth,this.linecap=t.linecap,this.linejoin=t.linejoin,this.fog=t.fog,this}},rl=new K,sl=new K,cm=new Le,$o=new Qs,Hc=new qi,Wu=new K,lm=new K,ol=class extends nn{constructor(t=new Ue,e=new ca){super(),this.isLine=!0,this.type="Line",this.geometry=t,this.material=e,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.updateMorphTargets()}copy(t,e){return super.copy(t,e),this.material=Array.isArray(t.material)?t.material.slice():t.material,this.geometry=t.geometry,this}computeLineDistances(){let t=this.geometry;if(t.index===null){let e=t.attributes.position,n=[0];for(let r=1,s=e.count;r<s;r++)rl.fromBufferAttribute(e,r-1),sl.fromBufferAttribute(e,r),n[r]=n[r-1],n[r]+=rl.distanceTo(sl);t.setAttribute("lineDistance",new oe(n,1))}else console.warn("THREE.Line.computeLineDistances(): Computation only possible with non-indexed BufferGeometry.");return this}raycast(t,e){let n=this.geometry,r=this.matrixWorld,s=t.params.Line.threshold,a=n.drawRange;if(n.boundingSphere===null&&n.computeBoundingSphere(),Hc.copy(n.boundingSphere),Hc.applyMatrix4(r),Hc.radius+=s,t.ray.intersectsSphere(Hc)===!1)return;cm.copy(r).invert(),$o.copy(t.ray).applyMatrix4(cm);let l=s/((this.scale.x+this.scale.y+this.scale.z)/3),u=l*l,h=this.isLineSegments?2:1,d=n.index,p=n.attributes.position;if(d!==null){let g=Math.max(0,a.start),x=Math.min(d.count,a.start+a.count);for(let b=g,y=x-1;b<y;b+=h){let _=d.getX(b),w=d.getX(b+1),E=Gc(this,t,$o,u,_,w,b);E&&e.push(E)}if(this.isLineLoop){let b=d.getX(x-1),y=d.getX(g),_=Gc(this,t,$o,u,b,y,x-1);_&&e.push(_)}}else{let g=Math.max(0,a.start),x=Math.min(p.count,a.start+a.count);for(let b=g,y=x-1;b<y;b+=h){let _=Gc(this,t,$o,u,b,b+1,b);_&&e.push(_)}if(this.isLineLoop){let b=Gc(this,t,$o,u,x-1,g,x-1);b&&e.push(b)}}}updateMorphTargets(){let e=this.geometry.morphAttributes,n=Object.keys(e);if(n.length>0){let r=e[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let s=0,a=r.length;s<a;s++){let l=r[s].name||String(s);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=s}}}}};function Gc(i,t,e,n,r,s,a){let l=i.geometry.attributes.position;if(rl.fromBufferAttribute(l,r),sl.fromBufferAttribute(l,s),e.distanceSqToSegment(rl,sl,Wu,lm)>n)return;Wu.applyMatrix4(i.matrixWorld);let h=t.ray.origin.distanceTo(Wu);if(!(h<t.near||h>t.far))return{distance:h,point:lm.clone().applyMatrix4(i.matrixWorld),index:a,face:null,faceIndex:null,barycoord:null,object:i}}var hm=new K,um=new K,al=class extends ol{constructor(t,e){super(t,e),this.isLineSegments=!0,this.type="LineSegments"}computeLineDistances(){let t=this.geometry;if(t.index===null){let e=t.attributes.position,n=[];for(let r=0,s=e.count;r<s;r+=2)hm.fromBufferAttribute(e,r),um.fromBufferAttribute(e,r+1),n[r]=r===0?0:n[r-1],n[r+1]=n[r]+hm.distanceTo(um);t.setAttribute("lineDistance",new oe(n,1))}else console.warn("THREE.LineSegments.computeLineDistances(): Computation only possible with non-indexed BufferGeometry.");return this}};var cl=class extends wi{constructor(t){super(),this.isPointsMaterial=!0,this.type="PointsMaterial",this.color=new qt(16777215),this.map=null,this.alphaMap=null,this.size=1,this.sizeAttenuation=!0,this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.color.copy(t.color),this.map=t.map,this.alphaMap=t.alphaMap,this.size=t.size,this.sizeAttenuation=t.sizeAttenuation,this.fog=t.fog,this}},fm=new Le,Qu=new Qs,Wc=new qi,Xc=new K,tf=class extends nn{constructor(t=new Ue,e=new cl){super(),this.isPoints=!0,this.type="Points",this.geometry=t,this.material=e,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.updateMorphTargets()}copy(t,e){return super.copy(t,e),this.material=Array.isArray(t.material)?t.material.slice():t.material,this.geometry=t.geometry,this}raycast(t,e){let n=this.geometry,r=this.matrixWorld,s=t.params.Points.threshold,a=n.drawRange;if(n.boundingSphere===null&&n.computeBoundingSphere(),Wc.copy(n.boundingSphere),Wc.applyMatrix4(r),Wc.radius+=s,t.ray.intersectsSphere(Wc)===!1)return;fm.copy(r).invert(),Qu.copy(t.ray).applyMatrix4(fm);let l=s/((this.scale.x+this.scale.y+this.scale.z)/3),u=l*l,h=n.index,f=n.attributes.position;if(h!==null){let p=Math.max(0,a.start),g=Math.min(h.count,a.start+a.count);for(let x=p,b=g;x<b;x++){let y=h.getX(x);Xc.fromBufferAttribute(f,y),dm(Xc,y,u,r,t,e,this)}}else{let p=Math.max(0,a.start),g=Math.min(f.count,a.start+a.count);for(let x=p,b=g;x<b;x++)Xc.fromBufferAttribute(f,x),dm(Xc,x,u,r,t,e,this)}}updateMorphTargets(){let e=this.geometry.morphAttributes,n=Object.keys(e);if(n.length>0){let r=e[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let s=0,a=r.length;s<a;s++){let l=r[s].name||String(s);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=s}}}}};function dm(i,t,e,n,r,s,a){let l=Qu.distanceSqToPoint(i);if(l<e){let u=new K;Qu.closestPointToPoint(i,u),u.applyMatrix4(n);let h=r.ray.origin.distanceTo(u);if(h<r.near||h>r.far)return;s.push({distance:h,distanceToRay:Math.sqrt(l),point:u,index:t,face:null,faceIndex:null,barycoord:null,object:a})}}var la=class extends An{constructor(t,e,n,r,s,a,l,u,h){super(t,e,n,r,s,a,l,u,h),this.isCanvasTexture=!0,this.needsUpdate=!0}},ha=class extends An{constructor(t,e,n=Ir,r,s,a,l=Un,u=Un,h,d=Zs,f=1){if(d!==Zs&&d!==oo)throw new Error("DepthTexture format must be either THREE.DepthFormat or THREE.DepthStencilFormat");let p={width:t,height:e,depth:f};super(p,r,s,a,l,u,d,n,h),this.isDepthTexture=!0,this.flipY=!1,this.generateMipmaps=!1,this.compareFunction=null}copy(t){return super.copy(t),this.source=new Ks(Object.assign({},t.image)),this.compareFunction=t.compareFunction,this}toJSON(t){let e=super.toJSON(t);return this.compareFunction!==null&&(e.compareFunction=this.compareFunction),e}},ua=class extends An{constructor(t=null){super(),this.sourceTexture=t,this.isExternalTexture=!0}copy(t){return super.copy(t),this.sourceTexture=t.sourceTexture,this}};var ef=class i extends Ue{constructor(t=1,e=32,n=0,r=Math.PI*2){super(),this.type="CircleGeometry",this.parameters={radius:t,segments:e,thetaStart:n,thetaLength:r},e=Math.max(3,e);let s=[],a=[],l=[],u=[],h=new K,d=new me;a.push(0,0,0),l.push(0,0,1),u.push(.5,.5);for(let f=0,p=3;f<=e;f++,p+=3){let g=n+f/e*r;h.x=t*Math.cos(g),h.y=t*Math.sin(g),a.push(h.x,h.y,h.z),l.push(0,0,1),d.x=(a[p]/t+1)/2,d.y=(a[p+1]/t+1)/2,u.push(d.x,d.y)}for(let f=1;f<=e;f++)s.push(f,f+1,0);this.setIndex(s),this.setAttribute("position",new oe(a,3)),this.setAttribute("normal",new oe(l,3)),this.setAttribute("uv",new oe(u,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radius,t.segments,t.thetaStart,t.thetaLength)}},ls=class i extends Ue{constructor(t=1,e=1,n=1,r=32,s=1,a=!1,l=0,u=Math.PI*2){super(),this.type="CylinderGeometry",this.parameters={radiusTop:t,radiusBottom:e,height:n,radialSegments:r,heightSegments:s,openEnded:a,thetaStart:l,thetaLength:u};let h=this;r=Math.floor(r),s=Math.floor(s);let d=[],f=[],p=[],g=[],x=0,b=[],y=n/2,_=0;w(),a===!1&&(t>0&&E(!0),e>0&&E(!1)),this.setIndex(d),this.setAttribute("position",new oe(f,3)),this.setAttribute("normal",new oe(p,3)),this.setAttribute("uv",new oe(g,2));function w(){let S=new K,A=new K,C=0,L=(e-t)/n;for(let I=0;I<=s;I++){let R=[],P=I/s,B=P*(e-t)+t;for(let U=0;U<=r;U++){let G=U/r,W=G*u+l,$=Math.sin(W),q=Math.cos(W);A.x=B*$,A.y=-P*n+y,A.z=B*q,f.push(A.x,A.y,A.z),S.set($,L,q).normalize(),p.push(S.x,S.y,S.z),g.push(G,1-P),R.push(x++)}b.push(R)}for(let I=0;I<r;I++)for(let R=0;R<s;R++){let P=b[R][I],B=b[R+1][I],U=b[R+1][I+1],G=b[R][I+1];(t>0||R!==0)&&(d.push(P,B,G),C+=3),(e>0||R!==s-1)&&(d.push(B,U,G),C+=3)}h.addGroup(_,C,0),_+=C}function E(S){let A=x,C=new me,L=new K,I=0,R=S===!0?t:e,P=S===!0?1:-1;for(let U=1;U<=r;U++)f.push(0,y*P,0),p.push(0,P,0),g.push(.5,.5),x++;let B=x;for(let U=0;U<=r;U++){let W=U/r*u+l,$=Math.cos(W),q=Math.sin(W);L.x=R*q,L.y=y*P,L.z=R*$,f.push(L.x,L.y,L.z),p.push(0,P,0),C.x=$*.5+.5,C.y=q*.5*P+.5,g.push(C.x,C.y),x++}for(let U=0;U<r;U++){let G=A+U,W=B+U;S===!0?d.push(W,W+1,G):d.push(W+1,W,G),I+=3}h.addGroup(_,I,S===!0?1:2),_+=I}}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radiusTop,t.radiusBottom,t.height,t.radialSegments,t.heightSegments,t.openEnded,t.thetaStart,t.thetaLength)}},fa=class i extends ls{constructor(t=1,e=1,n=32,r=1,s=!1,a=0,l=Math.PI*2){super(0,t,e,n,r,s,a,l),this.type="ConeGeometry",this.parameters={radius:t,height:e,radialSegments:n,heightSegments:r,openEnded:s,thetaStart:a,thetaLength:l}}static fromJSON(t){return new i(t.radius,t.height,t.radialSegments,t.heightSegments,t.openEnded,t.thetaStart,t.thetaLength)}},da=class i extends Ue{constructor(t=[],e=[],n=1,r=0){super(),this.type="PolyhedronGeometry",this.parameters={vertices:t,indices:e,radius:n,detail:r};let s=[],a=[];l(r),h(n),d(),this.setAttribute("position",new oe(s,3)),this.setAttribute("normal",new oe(s.slice(),3)),this.setAttribute("uv",new oe(a,2)),r===0?this.computeVertexNormals():this.normalizeNormals();function l(w){let E=new K,S=new K,A=new K;for(let C=0;C<e.length;C+=3)g(e[C+0],E),g(e[C+1],S),g(e[C+2],A),u(E,S,A,w)}function u(w,E,S,A){let C=A+1,L=[];for(let I=0;I<=C;I++){L[I]=[];let R=w.clone().lerp(S,I/C),P=E.clone().lerp(S,I/C),B=C-I;for(let U=0;U<=B;U++)U===0&&I===C?L[I][U]=R:L[I][U]=R.clone().lerp(P,U/B)}for(let I=0;I<C;I++)for(let R=0;R<2*(C-I)-1;R++){let P=Math.floor(R/2);R%2===0?(p(L[I][P+1]),p(L[I+1][P]),p(L[I][P])):(p(L[I][P+1]),p(L[I+1][P+1]),p(L[I+1][P]))}}function h(w){let E=new K;for(let S=0;S<s.length;S+=3)E.x=s[S+0],E.y=s[S+1],E.z=s[S+2],E.normalize().multiplyScalar(w),s[S+0]=E.x,s[S+1]=E.y,s[S+2]=E.z}function d(){let w=new K;for(let E=0;E<s.length;E+=3){w.x=s[E+0],w.y=s[E+1],w.z=s[E+2];let S=y(w)/2/Math.PI+.5,A=_(w)/Math.PI+.5;a.push(S,1-A)}x(),f()}function f(){for(let w=0;w<a.length;w+=6){let E=a[w+0],S=a[w+2],A=a[w+4],C=Math.max(E,S,A),L=Math.min(E,S,A);C>.9&&L<.1&&(E<.2&&(a[w+0]+=1),S<.2&&(a[w+2]+=1),A<.2&&(a[w+4]+=1))}}function p(w){s.push(w.x,w.y,w.z)}function g(w,E){let S=w*3;E.x=t[S+0],E.y=t[S+1],E.z=t[S+2]}function x(){let w=new K,E=new K,S=new K,A=new K,C=new me,L=new me,I=new me;for(let R=0,P=0;R<s.length;R+=9,P+=6){w.set(s[R+0],s[R+1],s[R+2]),E.set(s[R+3],s[R+4],s[R+5]),S.set(s[R+6],s[R+7],s[R+8]),C.set(a[P+0],a[P+1]),L.set(a[P+2],a[P+3]),I.set(a[P+4],a[P+5]),A.copy(w).add(E).add(S).divideScalar(3);let B=y(A);b(C,P+0,w,B),b(L,P+2,E,B),b(I,P+4,S,B)}}function b(w,E,S,A){A<0&&w.x===1&&(a[E]=w.x-1),S.x===0&&S.z===0&&(a[E]=A/2/Math.PI+.5)}function y(w){return Math.atan2(w.z,-w.x)}function _(w){return Math.atan2(-w.y,Math.sqrt(w.x*w.x+w.z*w.z))}}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.vertices,t.indices,t.radius,t.details)}},pa=class i extends da{constructor(t=1,e=0){let n=(1+Math.sqrt(5))/2,r=1/n,s=[-1,-1,-1,-1,-1,1,-1,1,-1,-1,1,1,1,-1,-1,1,-1,1,1,1,-1,1,1,1,0,-r,-n,0,-r,n,0,r,-n,0,r,n,-r,-n,0,-r,n,0,r,-n,0,r,n,0,-n,0,-r,n,0,-r,-n,0,r,n,0,r],a=[3,11,7,3,7,15,3,15,13,7,19,17,7,17,6,7,6,15,17,4,8,17,8,10,17,10,6,8,0,16,8,16,2,8,2,10,0,12,1,0,1,18,0,18,16,6,10,2,6,2,13,6,13,15,2,16,18,2,18,3,2,3,13,18,1,9,18,9,11,18,11,3,4,14,12,4,12,0,4,0,8,11,9,5,11,5,19,11,19,7,19,5,14,19,14,4,19,4,17,1,12,14,1,14,5,1,5,9];super(s,a,t,e),this.type="DodecahedronGeometry",this.parameters={radius:t,detail:e}}static fromJSON(t){return new i(t.radius,t.detail)}};var ma=class i extends da{constructor(t=1,e=0){let n=(1+Math.sqrt(5))/2,r=[-1,n,0,1,n,0,-1,-n,0,1,-n,0,0,-1,n,0,1,n,0,-1,-n,0,1,-n,n,0,-1,n,0,1,-n,0,-1,-n,0,1],s=[0,11,5,0,5,1,0,1,7,0,7,10,0,10,11,1,5,9,5,11,4,11,10,2,10,7,6,7,1,8,3,9,4,3,4,2,3,2,6,3,6,8,3,8,9,4,9,5,2,4,11,6,2,10,8,6,7,9,8,1];super(r,s,t,e),this.type="IcosahedronGeometry",this.parameters={radius:t,detail:e}}static fromJSON(t){return new i(t.radius,t.detail)}},nf=class i extends Ue{constructor(t=[new me(0,-.5),new me(.5,0),new me(0,.5)],e=12,n=0,r=Math.PI*2){super(),this.type="LatheGeometry",this.parameters={points:t,segments:e,phiStart:n,phiLength:r},e=Math.floor(e),r=Ee(r,0,Math.PI*2);let s=[],a=[],l=[],u=[],h=[],d=1/e,f=new K,p=new me,g=new K,x=new K,b=new K,y=0,_=0;for(let w=0;w<=t.length-1;w++)switch(w){case 0:y=t[w+1].x-t[w].x,_=t[w+1].y-t[w].y,g.x=_*1,g.y=-y,g.z=_*0,b.copy(g),g.normalize(),u.push(g.x,g.y,g.z);break;case t.length-1:u.push(b.x,b.y,b.z);break;default:y=t[w+1].x-t[w].x,_=t[w+1].y-t[w].y,g.x=_*1,g.y=-y,g.z=_*0,x.copy(g),g.x+=b.x,g.y+=b.y,g.z+=b.z,g.normalize(),u.push(g.x,g.y,g.z),b.copy(x)}for(let w=0;w<=e;w++){let E=n+w*d*r,S=Math.sin(E),A=Math.cos(E);for(let C=0;C<=t.length-1;C++){f.x=t[C].x*S,f.y=t[C].y,f.z=t[C].x*A,a.push(f.x,f.y,f.z),p.x=w/e,p.y=C/(t.length-1),l.push(p.x,p.y);let L=u[3*C+0]*S,I=u[3*C+1],R=u[3*C+0]*A;h.push(L,I,R)}}for(let w=0;w<e;w++)for(let E=0;E<t.length-1;E++){let S=E+w*t.length,A=S,C=S+t.length,L=S+t.length+1,I=S+1;s.push(A,C,I),s.push(L,I,C)}this.setIndex(s),this.setAttribute("position",new oe(a,3)),this.setAttribute("uv",new oe(l,2)),this.setAttribute("normal",new oe(h,3))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.points,t.segments,t.phiStart,t.phiLength)}};var Ai=class i extends Ue{constructor(t=1,e=1,n=1,r=1){super(),this.type="PlaneGeometry",this.parameters={width:t,height:e,widthSegments:n,heightSegments:r};let s=t/2,a=e/2,l=Math.floor(n),u=Math.floor(r),h=l+1,d=u+1,f=t/l,p=e/u,g=[],x=[],b=[],y=[];for(let _=0;_<d;_++){let w=_*p-a;for(let E=0;E<h;E++){let S=E*f-s;x.push(S,-w,0),b.push(0,0,1),y.push(E/l),y.push(1-_/u)}}for(let _=0;_<u;_++)for(let w=0;w<l;w++){let E=w+h*_,S=w+h*(_+1),A=w+1+h*(_+1),C=w+1+h*_;g.push(E,S,C),g.push(S,A,C)}this.setIndex(g),this.setAttribute("position",new oe(x,3)),this.setAttribute("normal",new oe(b,3)),this.setAttribute("uv",new oe(y,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.width,t.height,t.widthSegments,t.heightSegments)}},rf=class i extends Ue{constructor(t=.5,e=1,n=32,r=1,s=0,a=Math.PI*2){super(),this.type="RingGeometry",this.parameters={innerRadius:t,outerRadius:e,thetaSegments:n,phiSegments:r,thetaStart:s,thetaLength:a},n=Math.max(3,n),r=Math.max(1,r);let l=[],u=[],h=[],d=[],f=t,p=(e-t)/r,g=new K,x=new me;for(let b=0;b<=r;b++){for(let y=0;y<=n;y++){let _=s+y/n*a;g.x=f*Math.cos(_),g.y=f*Math.sin(_),u.push(g.x,g.y,g.z),h.push(0,0,1),x.x=(g.x/e+1)/2,x.y=(g.y/e+1)/2,d.push(x.x,x.y)}f+=p}for(let b=0;b<r;b++){let y=b*(n+1);for(let _=0;_<n;_++){let w=_+y,E=w,S=w+n+1,A=w+n+2,C=w+1;l.push(E,S,C),l.push(S,A,C)}}this.setIndex(l),this.setAttribute("position",new oe(u,3)),this.setAttribute("normal",new oe(h,3)),this.setAttribute("uv",new oe(d,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.innerRadius,t.outerRadius,t.thetaSegments,t.phiSegments,t.thetaStart,t.thetaLength)}};var ga=class i extends Ue{constructor(t=1,e=32,n=16,r=0,s=Math.PI*2,a=0,l=Math.PI){super(),this.type="SphereGeometry",this.parameters={radius:t,widthSegments:e,heightSegments:n,phiStart:r,phiLength:s,thetaStart:a,thetaLength:l},e=Math.max(3,Math.floor(e)),n=Math.max(2,Math.floor(n));let u=Math.min(a+l,Math.PI),h=0,d=[],f=new K,p=new K,g=[],x=[],b=[],y=[];for(let _=0;_<=n;_++){let w=[],E=_/n,S=0;_===0&&a===0?S=.5/e:_===n&&u===Math.PI&&(S=-.5/e);for(let A=0;A<=e;A++){let C=A/e;f.x=-t*Math.cos(r+C*s)*Math.sin(a+E*l),f.y=t*Math.cos(a+E*l),f.z=t*Math.sin(r+C*s)*Math.sin(a+E*l),x.push(f.x,f.y,f.z),p.copy(f).normalize(),b.push(p.x,p.y,p.z),y.push(C+S,1-E),w.push(h++)}d.push(w)}for(let _=0;_<n;_++)for(let w=0;w<e;w++){let E=d[_][w+1],S=d[_][w],A=d[_+1][w],C=d[_+1][w+1];(_!==0||a>0)&&g.push(E,S,C),(_!==n-1||u<Math.PI)&&g.push(S,A,C)}this.setIndex(g),this.setAttribute("position",new oe(x,3)),this.setAttribute("normal",new oe(b,3)),this.setAttribute("uv",new oe(y,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radius,t.widthSegments,t.heightSegments,t.phiStart,t.phiLength,t.thetaStart,t.thetaLength)}};var sf=class i extends Ue{constructor(t=1,e=.4,n=12,r=48,s=Math.PI*2){super(),this.type="TorusGeometry",this.parameters={radius:t,tube:e,radialSegments:n,tubularSegments:r,arc:s},n=Math.floor(n),r=Math.floor(r);let a=[],l=[],u=[],h=[],d=new K,f=new K,p=new K;for(let g=0;g<=n;g++)for(let x=0;x<=r;x++){let b=x/r*s,y=g/n*Math.PI*2;f.x=(t+e*Math.cos(y))*Math.cos(b),f.y=(t+e*Math.cos(y))*Math.sin(b),f.z=e*Math.sin(y),l.push(f.x,f.y,f.z),d.x=t*Math.cos(b),d.y=t*Math.sin(b),p.subVectors(f,d).normalize(),u.push(p.x,p.y,p.z),h.push(x/r),h.push(g/n)}for(let g=1;g<=n;g++)for(let x=1;x<=r;x++){let b=(r+1)*g+x-1,y=(r+1)*(g-1)+x-1,_=(r+1)*(g-1)+x,w=(r+1)*g+x;a.push(b,y,w),a.push(y,_,w)}this.setIndex(a),this.setAttribute("position",new oe(l,3)),this.setAttribute("normal",new oe(u,3)),this.setAttribute("uv",new oe(h,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radius,t.tube,t.radialSegments,t.tubularSegments,t.arc)}};var of=class extends wi{constructor(t){super(),this.isMeshStandardMaterial=!0,this.type="MeshStandardMaterial",this.defines={STANDARD:""},this.color=new qt(16777215),this.roughness=1,this.metalness=0,this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new qt(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=ph,this.normalScale=new me(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.roughnessMap=null,this.metalnessMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Cn,this.envMapIntensity=1,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.defines={STANDARD:""},this.color.copy(t.color),this.roughness=t.roughness,this.metalness=t.metalness,this.map=t.map,this.lightMap=t.lightMap,this.lightMapIntensity=t.lightMapIntensity,this.aoMap=t.aoMap,this.aoMapIntensity=t.aoMapIntensity,this.emissive.copy(t.emissive),this.emissiveMap=t.emissiveMap,this.emissiveIntensity=t.emissiveIntensity,this.bumpMap=t.bumpMap,this.bumpScale=t.bumpScale,this.normalMap=t.normalMap,this.normalMapType=t.normalMapType,this.normalScale.copy(t.normalScale),this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this.roughnessMap=t.roughnessMap,this.metalnessMap=t.metalnessMap,this.alphaMap=t.alphaMap,this.envMap=t.envMap,this.envMapRotation.copy(t.envMapRotation),this.envMapIntensity=t.envMapIntensity,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.wireframeLinecap=t.wireframeLinecap,this.wireframeLinejoin=t.wireframeLinejoin,this.flatShading=t.flatShading,this.fog=t.fog,this}};var yn=class extends wi{constructor(t){super(),this.isMeshLambertMaterial=!0,this.type="MeshLambertMaterial",this.color=new qt(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new qt(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=ph,this.normalScale=new me(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Cn,this.combine=Rl,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.color.copy(t.color),this.map=t.map,this.lightMap=t.lightMap,this.lightMapIntensity=t.lightMapIntensity,this.aoMap=t.aoMap,this.aoMapIntensity=t.aoMapIntensity,this.emissive.copy(t.emissive),this.emissiveMap=t.emissiveMap,this.emissiveIntensity=t.emissiveIntensity,this.bumpMap=t.bumpMap,this.bumpScale=t.bumpScale,this.normalMap=t.normalMap,this.normalMapType=t.normalMapType,this.normalScale.copy(t.normalScale),this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this.specularMap=t.specularMap,this.alphaMap=t.alphaMap,this.envMap=t.envMap,this.envMapRotation.copy(t.envMapRotation),this.combine=t.combine,this.reflectivity=t.reflectivity,this.refractionRatio=t.refractionRatio,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.wireframeLinecap=t.wireframeLinecap,this.wireframeLinejoin=t.wireframeLinejoin,this.flatShading=t.flatShading,this.fog=t.fog,this}},ll=class extends wi{constructor(t){super(),this.isMeshDepthMaterial=!0,this.type="MeshDepthMaterial",this.depthPacking=Ym,this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.wireframe=!1,this.wireframeLinewidth=1,this.setValues(t)}copy(t){return super.copy(t),this.depthPacking=t.depthPacking,this.map=t.map,this.alphaMap=t.alphaMap,this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this}},hl=class extends wi{constructor(t){super(),this.isMeshDistanceMaterial=!0,this.type="MeshDistanceMaterial",this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.setValues(t)}copy(t){return super.copy(t),this.map=t.map,this.alphaMap=t.alphaMap,this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this}};function qc(i,t){return!i||i.constructor===t?i:typeof t.BYTES_PER_ELEMENT=="number"?new t(i):Array.prototype.slice.call(i)}function W1(i){return ArrayBuffer.isView(i)&&!(i instanceof DataView)}var hs=class{constructor(t,e,n,r){this.parameterPositions=t,this._cachedIndex=0,this.resultBuffer=r!==void 0?r:new e.constructor(n),this.sampleValues=e,this.valueSize=n,this.settings=null,this.DefaultSettings_={}}evaluate(t){let e=this.parameterPositions,n=this._cachedIndex,r=e[n],s=e[n-1];t:{e:{let a;n:{i:if(!(t<r)){for(let l=n+2;;){if(r===void 0){if(t<s)break i;return n=e.length,this._cachedIndex=n,this.copySampleValue_(n-1)}if(n===l)break;if(s=r,r=e[++n],t<r)break e}a=e.length;break n}if(!(t>=s)){let l=e[1];t<l&&(n=2,s=l);for(let u=n-2;;){if(s===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(n===u)break;if(r=s,s=e[--n-1],t>=s)break e}a=n,n=0;break n}break t}for(;n<a;){let l=n+a>>>1;t<e[l]?a=l:n=l+1}if(r=e[n],s=e[n-1],s===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(r===void 0)return n=e.length,this._cachedIndex=n,this.copySampleValue_(n-1)}this._cachedIndex=n,this.intervalChanged_(n,s,r)}return this.interpolate_(n,s,t,r)}getSettings_(){return this.settings||this.DefaultSettings_}copySampleValue_(t){let e=this.resultBuffer,n=this.sampleValues,r=this.valueSize,s=t*r;for(let a=0;a!==r;++a)e[a]=n[s+a];return e}interpolate_(){throw new Error("call to abstract method")}intervalChanged_(){}},ul=class extends hs{constructor(t,e,n,r){super(t,e,n,r),this._weightPrev=-0,this._offsetPrev=-0,this._weightNext=-0,this._offsetNext=-0,this.DefaultSettings_={endingStart:$u,endingEnd:$u}}intervalChanged_(t,e,n){let r=this.parameterPositions,s=t-2,a=t+1,l=r[s],u=r[a];if(l===void 0)switch(this.getSettings_().endingStart){case Yu:s=t,l=2*e-n;break;case ju:s=r.length-2,l=e+r[s]-r[s+1];break;default:s=t,l=n}if(u===void 0)switch(this.getSettings_().endingEnd){case Yu:a=t,u=2*n-e;break;case ju:a=1,u=n+r[1]-r[0];break;default:a=t-1,u=e}let h=(n-e)*.5,d=this.valueSize;this._weightPrev=h/(e-l),this._weightNext=h/(u-n),this._offsetPrev=s*d,this._offsetNext=a*d}interpolate_(t,e,n,r){let s=this.resultBuffer,a=this.sampleValues,l=this.valueSize,u=t*l,h=u-l,d=this._offsetPrev,f=this._offsetNext,p=this._weightPrev,g=this._weightNext,x=(n-e)/(r-e),b=x*x,y=b*x,_=-p*y+2*p*b-p*x,w=(1+p)*y+(-1.5-2*p)*b+(-.5+p)*x+1,E=(-1-g)*y+(1.5+g)*b+.5*x,S=g*y-g*b;for(let A=0;A!==l;++A)s[A]=_*a[d+A]+w*a[h+A]+E*a[u+A]+S*a[f+A];return s}},fl=class extends hs{constructor(t,e,n,r){super(t,e,n,r)}interpolate_(t,e,n,r){let s=this.resultBuffer,a=this.sampleValues,l=this.valueSize,u=t*l,h=u-l,d=(n-e)/(r-e),f=1-d;for(let p=0;p!==l;++p)s[p]=a[h+p]*f+a[u+p]*d;return s}},dl=class extends hs{constructor(t,e,n,r){super(t,e,n,r)}interpolate_(t){return this.copySampleValue_(t-1)}},Yn=class{constructor(t,e,n,r){if(t===void 0)throw new Error("THREE.KeyframeTrack: track name is undefined");if(e===void 0||e.length===0)throw new Error("THREE.KeyframeTrack: no keyframes in track named "+t);this.name=t,this.times=qc(e,this.TimeBufferType),this.values=qc(n,this.ValueBufferType),this.setInterpolation(r||this.DefaultInterpolation)}static toJSON(t){let e=t.constructor,n;if(e.toJSON!==this.toJSON)n=e.toJSON(t);else{n={name:t.name,times:qc(t.times,Array),values:qc(t.values,Array)};let r=t.getInterpolation();r!==t.DefaultInterpolation&&(n.interpolation=r)}return n.type=t.ValueTypeName,n}InterpolantFactoryMethodDiscrete(t){return new dl(this.times,this.values,this.getValueSize(),t)}InterpolantFactoryMethodLinear(t){return new fl(this.times,this.values,this.getValueSize(),t)}InterpolantFactoryMethodSmooth(t){return new ul(this.times,this.values,this.getValueSize(),t)}setInterpolation(t){let e;switch(t){case jo:e=this.InterpolantFactoryMethodDiscrete;break;case Jc:e=this.InterpolantFactoryMethodLinear;break;case $c:e=this.InterpolantFactoryMethodSmooth;break}if(e===void 0){let n="unsupported interpolation for "+this.ValueTypeName+" keyframe track named "+this.name;if(this.createInterpolant===void 0)if(t!==this.DefaultInterpolation)this.setInterpolation(this.DefaultInterpolation);else throw new Error(n);return console.warn("THREE.KeyframeTrack:",n),this}return this.createInterpolant=e,this}getInterpolation(){switch(this.createInterpolant){case this.InterpolantFactoryMethodDiscrete:return jo;case this.InterpolantFactoryMethodLinear:return Jc;case this.InterpolantFactoryMethodSmooth:return $c}}getValueSize(){return this.values.length/this.times.length}shift(t){if(t!==0){let e=this.times;for(let n=0,r=e.length;n!==r;++n)e[n]+=t}return this}scale(t){if(t!==1){let e=this.times;for(let n=0,r=e.length;n!==r;++n)e[n]*=t}return this}trim(t,e){let n=this.times,r=n.length,s=0,a=r-1;for(;s!==r&&n[s]<t;)++s;for(;a!==-1&&n[a]>e;)--a;if(++a,s!==0||a!==r){s>=a&&(a=Math.max(a,1),s=a-1);let l=this.getValueSize();this.times=n.slice(s,a),this.values=this.values.slice(s*l,a*l)}return this}validate(){let t=!0,e=this.getValueSize();e-Math.floor(e)!==0&&(console.error("THREE.KeyframeTrack: Invalid value size in track.",this),t=!1);let n=this.times,r=this.values,s=n.length;s===0&&(console.error("THREE.KeyframeTrack: Track is empty.",this),t=!1);let a=null;for(let l=0;l!==s;l++){let u=n[l];if(typeof u=="number"&&isNaN(u)){console.error("THREE.KeyframeTrack: Time is not a valid number.",this,l,u),t=!1;break}if(a!==null&&a>u){console.error("THREE.KeyframeTrack: Out of order keys.",this,l,u,a),t=!1;break}a=u}if(r!==void 0&&W1(r))for(let l=0,u=r.length;l!==u;++l){let h=r[l];if(isNaN(h)){console.error("THREE.KeyframeTrack: Value is not a valid number.",this,l,h),t=!1;break}}return t}optimize(){let t=this.times.slice(),e=this.values.slice(),n=this.getValueSize(),r=this.getInterpolation()===$c,s=t.length-1,a=1;for(let l=1;l<s;++l){let u=!1,h=t[l],d=t[l+1];if(h!==d&&(l!==1||h!==t[0]))if(r)u=!0;else{let f=l*n,p=f-n,g=f+n;for(let x=0;x!==n;++x){let b=e[f+x];if(b!==e[p+x]||b!==e[g+x]){u=!0;break}}}if(u){if(l!==a){t[a]=t[l];let f=l*n,p=a*n;for(let g=0;g!==n;++g)e[p+g]=e[f+g]}++a}}if(s>0){t[a]=t[s];for(let l=s*n,u=a*n,h=0;h!==n;++h)e[u+h]=e[l+h];++a}return a!==t.length?(this.times=t.slice(0,a),this.values=e.slice(0,a*n)):(this.times=t,this.values=e),this}clone(){let t=this.times.slice(),e=this.values.slice(),n=this.constructor,r=new n(this.name,t,e);return r.createInterpolant=this.createInterpolant,r}};Yn.prototype.ValueTypeName="";Yn.prototype.TimeBufferType=Float32Array;Yn.prototype.ValueBufferType=Float32Array;Yn.prototype.DefaultInterpolation=Jc;var Rr=class extends Yn{constructor(t,e,n){super(t,e,n)}};Rr.prototype.ValueTypeName="bool";Rr.prototype.ValueBufferType=Array;Rr.prototype.DefaultInterpolation=jo;Rr.prototype.InterpolantFactoryMethodLinear=void 0;Rr.prototype.InterpolantFactoryMethodSmooth=void 0;var pl=class extends Yn{constructor(t,e,n,r){super(t,e,n,r)}};pl.prototype.ValueTypeName="color";var ml=class extends Yn{constructor(t,e,n,r){super(t,e,n,r)}};ml.prototype.ValueTypeName="number";var gl=class extends hs{constructor(t,e,n,r){super(t,e,n,r)}interpolate_(t,e,n,r){let s=this.resultBuffer,a=this.sampleValues,l=this.valueSize,u=(n-e)/(r-e),h=t*l;for(let d=h+l;h!==d;h+=4)si.slerpFlat(s,0,a,h-l,a,h,u);return s}},_a=class extends Yn{constructor(t,e,n,r){super(t,e,n,r)}InterpolantFactoryMethodLinear(t){return new gl(this.times,this.values,this.getValueSize(),t)}};_a.prototype.ValueTypeName="quaternion";_a.prototype.InterpolantFactoryMethodSmooth=void 0;var Pr=class extends Yn{constructor(t,e,n){super(t,e,n)}};Pr.prototype.ValueTypeName="string";Pr.prototype.ValueBufferType=Array;Pr.prototype.DefaultInterpolation=jo;Pr.prototype.InterpolantFactoryMethodLinear=void 0;Pr.prototype.InterpolantFactoryMethodSmooth=void 0;var _l=class extends Yn{constructor(t,e,n,r){super(t,e,n,r)}};_l.prototype.ValueTypeName="vector";var vl=class{constructor(t,e,n){let r=this,s=!1,a=0,l=0,u,h=[];this.onStart=void 0,this.onLoad=t,this.onProgress=e,this.onError=n,this.abortController=new AbortController,this.itemStart=function(d){l++,s===!1&&r.onStart!==void 0&&r.onStart(d,a,l),s=!0},this.itemEnd=function(d){a++,r.onProgress!==void 0&&r.onProgress(d,a,l),a===l&&(s=!1,r.onLoad!==void 0&&r.onLoad())},this.itemError=function(d){r.onError!==void 0&&r.onError(d)},this.resolveURL=function(d){return u?u(d):d},this.setURLModifier=function(d){return u=d,this},this.addHandler=function(d,f){return h.push(d,f),this},this.removeHandler=function(d){let f=h.indexOf(d);return f!==-1&&h.splice(f,2),this},this.getHandler=function(d){for(let f=0,p=h.length;f<p;f+=2){let g=h[f],x=h[f+1];if(g.global&&(g.lastIndex=0),g.test(d))return x}return null},this.abort=function(){return this.abortController.abort(),this.abortController=new AbortController,this}}},cg=new vl,yl=class{constructor(t){this.manager=t!==void 0?t:cg,this.crossOrigin="anonymous",this.withCredentials=!1,this.path="",this.resourcePath="",this.requestHeader={}}load(){}loadAsync(t,e){let n=this;return new Promise(function(r,s){n.load(t,r,e,s)})}parse(){}setCrossOrigin(t){return this.crossOrigin=t,this}setWithCredentials(t){return this.withCredentials=t,this}setPath(t){return this.path=t,this}setResourcePath(t){return this.resourcePath=t,this}setRequestHeader(t){return this.requestHeader=t,this}abort(){return this}};yl.DEFAULT_MATERIAL_NAME="__DEFAULT";var no=class extends nn{constructor(t,e=1){super(),this.isLight=!0,this.type="Light",this.color=new qt(t),this.intensity=e}dispose(){}copy(t,e){return super.copy(t,e),this.color.copy(t.color),this.intensity=t.intensity,this}toJSON(t){let e=super.toJSON(t);return e.object.color=this.color.getHex(),e.object.intensity=this.intensity,this.groundColor!==void 0&&(e.object.groundColor=this.groundColor.getHex()),this.distance!==void 0&&(e.object.distance=this.distance),this.angle!==void 0&&(e.object.angle=this.angle),this.decay!==void 0&&(e.object.decay=this.decay),this.penumbra!==void 0&&(e.object.penumbra=this.penumbra),this.shadow!==void 0&&(e.object.shadow=this.shadow.toJSON()),this.target!==void 0&&(e.object.target=this.target.uuid),e}},va=class extends no{constructor(t,e,n){super(t,n),this.isHemisphereLight=!0,this.type="HemisphereLight",this.position.copy(nn.DEFAULT_UP),this.updateMatrix(),this.groundColor=new qt(e)}copy(t,e){return super.copy(t,e),this.groundColor.copy(t.groundColor),this}},Xu=new Le,pm=new K,mm=new K,xl=class{constructor(t){this.camera=t,this.intensity=1,this.bias=0,this.normalBias=0,this.radius=1,this.blurSamples=8,this.mapSize=new me(512,512),this.mapType=Ci,this.map=null,this.mapPass=null,this.matrix=new Le,this.autoUpdate=!0,this.needsUpdate=!1,this._frustum=new eo,this._frameExtents=new me(1,1),this._viewportCount=1,this._viewports=[new De(0,0,1,1)]}getViewportCount(){return this._viewportCount}getFrustum(){return this._frustum}updateMatrices(t){let e=this.camera,n=this.matrix;pm.setFromMatrixPosition(t.matrixWorld),e.position.copy(pm),mm.setFromMatrixPosition(t.target.matrixWorld),e.lookAt(mm),e.updateMatrixWorld(),Xu.multiplyMatrices(e.projectionMatrix,e.matrixWorldInverse),this._frustum.setFromProjectionMatrix(Xu,e.coordinateSystem,e.reversedDepth),e.reversedDepth?n.set(.5,0,0,.5,0,.5,0,.5,0,0,1,0,0,0,0,1):n.set(.5,0,0,.5,0,.5,0,.5,0,0,.5,.5,0,0,0,1),n.multiply(Xu)}getViewport(t){return this._viewports[t]}getFrameExtents(){return this._frameExtents}dispose(){this.map&&this.map.dispose(),this.mapPass&&this.mapPass.dispose()}copy(t){return this.camera=t.camera.clone(),this.intensity=t.intensity,this.bias=t.bias,this.radius=t.radius,this.autoUpdate=t.autoUpdate,this.needsUpdate=t.needsUpdate,this.normalBias=t.normalBias,this.blurSamples=t.blurSamples,this.mapSize.copy(t.mapSize),this}clone(){return new this.constructor().copy(this)}toJSON(){let t={};return this.intensity!==1&&(t.intensity=this.intensity),this.bias!==0&&(t.bias=this.bias),this.normalBias!==0&&(t.normalBias=this.normalBias),this.radius!==1&&(t.radius=this.radius),(this.mapSize.x!==512||this.mapSize.y!==512)&&(t.mapSize=this.mapSize.toArray()),t.camera=this.camera.toJSON(!1).object,delete t.camera.matrix,t}};var gm=new Le,Yo=new K,qu=new K,af=class extends xl{constructor(){super(new En(90,1,.5,500)),this.isPointLightShadow=!0,this._frameExtents=new me(4,2),this._viewportCount=6,this._viewports=[new De(2,1,1,1),new De(0,1,1,1),new De(3,1,1,1),new De(1,1,1,1),new De(3,0,1,1),new De(1,0,1,1)],this._cubeDirections=[new K(1,0,0),new K(-1,0,0),new K(0,0,1),new K(0,0,-1),new K(0,1,0),new K(0,-1,0)],this._cubeUps=[new K(0,1,0),new K(0,1,0),new K(0,1,0),new K(0,1,0),new K(0,0,1),new K(0,0,-1)]}updateMatrices(t,e=0){let n=this.camera,r=this.matrix,s=t.distance||n.far;s!==n.far&&(n.far=s,n.updateProjectionMatrix()),Yo.setFromMatrixPosition(t.matrixWorld),n.position.copy(Yo),qu.copy(n.position),qu.add(this._cubeDirections[e]),n.up.copy(this._cubeUps[e]),n.lookAt(qu),n.updateMatrixWorld(),r.makeTranslation(-Yo.x,-Yo.y,-Yo.z),gm.multiplyMatrices(n.projectionMatrix,n.matrixWorldInverse),this._frustum.setFromProjectionMatrix(gm,n.coordinateSystem,n.reversedDepth)}},cf=class extends no{constructor(t,e,n=0,r=2){super(t,e),this.isPointLight=!0,this.type="PointLight",this.distance=n,this.decay=r,this.shadow=new af}get power(){return this.intensity*4*Math.PI}set power(t){this.intensity=t/(4*Math.PI)}dispose(){this.shadow.dispose()}copy(t,e){return super.copy(t,e),this.distance=t.distance,this.decay=t.decay,this.shadow=t.shadow.clone(),this}},ya=class extends ia{constructor(t=-1,e=1,n=1,r=-1,s=.1,a=2e3){super(),this.isOrthographicCamera=!0,this.type="OrthographicCamera",this.zoom=1,this.view=null,this.left=t,this.right=e,this.top=n,this.bottom=r,this.near=s,this.far=a,this.updateProjectionMatrix()}copy(t,e){return super.copy(t,e),this.left=t.left,this.right=t.right,this.top=t.top,this.bottom=t.bottom,this.near=t.near,this.far=t.far,this.zoom=t.zoom,this.view=t.view===null?null:Object.assign({},t.view),this}setViewOffset(t,e,n,r,s,a){this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=t,this.view.fullHeight=e,this.view.offsetX=n,this.view.offsetY=r,this.view.width=s,this.view.height=a,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let t=(this.right-this.left)/(2*this.zoom),e=(this.top-this.bottom)/(2*this.zoom),n=(this.right+this.left)/2,r=(this.top+this.bottom)/2,s=n-t,a=n+t,l=r+e,u=r-e;if(this.view!==null&&this.view.enabled){let h=(this.right-this.left)/this.view.fullWidth/this.zoom,d=(this.top-this.bottom)/this.view.fullHeight/this.zoom;s+=h*this.view.offsetX,a=s+h*this.view.width,l-=d*this.view.offsetY,u=l-d*this.view.height}this.projectionMatrix.makeOrthographic(s,a,l,u,this.near,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(t){let e=super.toJSON(t);return e.object.zoom=this.zoom,e.object.left=this.left,e.object.right=this.right,e.object.top=this.top,e.object.bottom=this.bottom,e.object.near=this.near,e.object.far=this.far,this.view!==null&&(e.object.view=Object.assign({},this.view)),e}},lf=class extends xl{constructor(){super(new ya(-5,5,5,-5,.5,500)),this.isDirectionalLightShadow=!0}},xa=class extends no{constructor(t,e){super(t,e),this.isDirectionalLight=!0,this.type="DirectionalLight",this.position.copy(nn.DEFAULT_UP),this.updateMatrix(),this.target=new nn,this.shadow=new lf}dispose(){this.shadow.dispose()}copy(t){return super.copy(t),this.target=t.target.clone(),this.shadow=t.shadow.clone(),this}};var bl=class extends En{constructor(t=[]){super(),this.isArrayCamera=!0,this.isMultiViewCamera=!1,this.cameras=t}};var Rf="\\[\\]\\.:\\/",X1=new RegExp("["+Rf+"]","g"),Pf="[^"+Rf+"]",q1="[^"+Rf.replace("\\.","")+"]",$1=/((?:WC+[\/:])*)/.source.replace("WC",Pf),Y1=/(WCOD+)?/.source.replace("WCOD",q1),j1=/(?:\.(WC+)(?:\[(.+)\])?)?/.source.replace("WC",Pf),Z1=/\.(WC+)(?:\[(.+)\])?/.source.replace("WC",Pf),J1=new RegExp("^"+$1+Y1+j1+Z1+"$"),K1=["material","materials","bones","map"],hf=class{constructor(t,e,n){let r=n||ze.parseTrackName(e);this._targetGroup=t,this._bindings=t.subscribe_(e,r)}getValue(t,e){this.bind();let n=this._targetGroup.nCachedObjects_,r=this._bindings[n];r!==void 0&&r.getValue(t,e)}setValue(t,e){let n=this._bindings;for(let r=this._targetGroup.nCachedObjects_,s=n.length;r!==s;++r)n[r].setValue(t,e)}bind(){let t=this._bindings;for(let e=this._targetGroup.nCachedObjects_,n=t.length;e!==n;++e)t[e].bind()}unbind(){let t=this._bindings;for(let e=this._targetGroup.nCachedObjects_,n=t.length;e!==n;++e)t[e].unbind()}},ze=class i{constructor(t,e,n){this.path=e,this.parsedPath=n||i.parseTrackName(e),this.node=i.findNode(t,this.parsedPath.nodeName),this.rootNode=t,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}static create(t,e,n){return t&&t.isAnimationObjectGroup?new i.Composite(t,e,n):new i(t,e,n)}static sanitizeNodeName(t){return t.replace(/\s/g,"_").replace(X1,"")}static parseTrackName(t){let e=J1.exec(t);if(e===null)throw new Error("PropertyBinding: Cannot parse trackName: "+t);let n={nodeName:e[2],objectName:e[3],objectIndex:e[4],propertyName:e[5],propertyIndex:e[6]},r=n.nodeName&&n.nodeName.lastIndexOf(".");if(r!==void 0&&r!==-1){let s=n.nodeName.substring(r+1);K1.indexOf(s)!==-1&&(n.nodeName=n.nodeName.substring(0,r),n.objectName=s)}if(n.propertyName===null||n.propertyName.length===0)throw new Error("PropertyBinding: can not parse propertyName from trackName: "+t);return n}static findNode(t,e){if(e===void 0||e===""||e==="."||e===-1||e===t.name||e===t.uuid)return t;if(t.skeleton){let n=t.skeleton.getBoneByName(e);if(n!==void 0)return n}if(t.children){let n=function(s){for(let a=0;a<s.length;a++){let l=s[a];if(l.name===e||l.uuid===e)return l;let u=n(l.children);if(u)return u}return null},r=n(t.children);if(r)return r}return null}_getValue_unavailable(){}_setValue_unavailable(){}_getValue_direct(t,e){t[e]=this.targetObject[this.propertyName]}_getValue_array(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)t[e++]=n[r]}_getValue_arrayElement(t,e){t[e]=this.resolvedProperty[this.propertyIndex]}_getValue_toArray(t,e){this.resolvedProperty.toArray(t,e)}_setValue_direct(t,e){this.targetObject[this.propertyName]=t[e]}_setValue_direct_setNeedsUpdate(t,e){this.targetObject[this.propertyName]=t[e],this.targetObject.needsUpdate=!0}_setValue_direct_setMatrixWorldNeedsUpdate(t,e){this.targetObject[this.propertyName]=t[e],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_array(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=t[e++]}_setValue_array_setNeedsUpdate(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=t[e++];this.targetObject.needsUpdate=!0}_setValue_array_setMatrixWorldNeedsUpdate(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=t[e++];this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_arrayElement(t,e){this.resolvedProperty[this.propertyIndex]=t[e]}_setValue_arrayElement_setNeedsUpdate(t,e){this.resolvedProperty[this.propertyIndex]=t[e],this.targetObject.needsUpdate=!0}_setValue_arrayElement_setMatrixWorldNeedsUpdate(t,e){this.resolvedProperty[this.propertyIndex]=t[e],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_fromArray(t,e){this.resolvedProperty.fromArray(t,e)}_setValue_fromArray_setNeedsUpdate(t,e){this.resolvedProperty.fromArray(t,e),this.targetObject.needsUpdate=!0}_setValue_fromArray_setMatrixWorldNeedsUpdate(t,e){this.resolvedProperty.fromArray(t,e),this.targetObject.matrixWorldNeedsUpdate=!0}_getValue_unbound(t,e){this.bind(),this.getValue(t,e)}_setValue_unbound(t,e){this.bind(),this.setValue(t,e)}bind(){let t=this.node,e=this.parsedPath,n=e.objectName,r=e.propertyName,s=e.propertyIndex;if(t||(t=i.findNode(this.rootNode,e.nodeName),this.node=t),this.getValue=this._getValue_unavailable,this.setValue=this._setValue_unavailable,!t){console.warn("THREE.PropertyBinding: No target node found for track: "+this.path+".");return}if(n){let h=e.objectIndex;switch(n){case"materials":if(!t.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!t.material.materials){console.error("THREE.PropertyBinding: Can not bind to material.materials as node.material does not have a materials array.",this);return}t=t.material.materials;break;case"bones":if(!t.skeleton){console.error("THREE.PropertyBinding: Can not bind to bones as node does not have a skeleton.",this);return}t=t.skeleton.bones;for(let d=0;d<t.length;d++)if(t[d].name===h){h=d;break}break;case"map":if("map"in t){t=t.map;break}if(!t.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!t.material.map){console.error("THREE.PropertyBinding: Can not bind to material.map as node.material does not have a map.",this);return}t=t.material.map;break;default:if(t[n]===void 0){console.error("THREE.PropertyBinding: Can not bind to objectName of node undefined.",this);return}t=t[n]}if(h!==void 0){if(t[h]===void 0){console.error("THREE.PropertyBinding: Trying to bind to objectIndex of objectName, but is undefined.",this,t);return}t=t[h]}}let a=t[r];if(a===void 0){let h=e.nodeName;console.error("THREE.PropertyBinding: Trying to update property for track: "+h+"."+r+" but it wasn't found.",t);return}let l=this.Versioning.None;this.targetObject=t,t.isMaterial===!0?l=this.Versioning.NeedsUpdate:t.isObject3D===!0&&(l=this.Versioning.MatrixWorldNeedsUpdate);let u=this.BindingType.Direct;if(s!==void 0){if(r==="morphTargetInfluences"){if(!t.geometry){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.",this);return}if(!t.geometry.morphAttributes){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.morphAttributes.",this);return}t.morphTargetDictionary[s]!==void 0&&(s=t.morphTargetDictionary[s])}u=this.BindingType.ArrayElement,this.resolvedProperty=a,this.propertyIndex=s}else a.fromArray!==void 0&&a.toArray!==void 0?(u=this.BindingType.HasFromToArray,this.resolvedProperty=a):Array.isArray(a)?(u=this.BindingType.EntireArray,this.resolvedProperty=a):this.propertyName=r;this.getValue=this.GetterByBindingType[u],this.setValue=this.SetterByBindingTypeAndVersioning[u][l]}unbind(){this.node=null,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}};ze.Composite=hf;ze.prototype.BindingType={Direct:0,EntireArray:1,ArrayElement:2,HasFromToArray:3};ze.prototype.Versioning={None:0,NeedsUpdate:1,MatrixWorldNeedsUpdate:2};ze.prototype.GetterByBindingType=[ze.prototype._getValue_direct,ze.prototype._getValue_array,ze.prototype._getValue_arrayElement,ze.prototype._getValue_toArray];ze.prototype.SetterByBindingTypeAndVersioning=[[ze.prototype._setValue_direct,ze.prototype._setValue_direct_setNeedsUpdate,ze.prototype._setValue_direct_setMatrixWorldNeedsUpdate],[ze.prototype._setValue_array,ze.prototype._setValue_array_setNeedsUpdate,ze.prototype._setValue_array_setMatrixWorldNeedsUpdate],[ze.prototype._setValue_arrayElement,ze.prototype._setValue_arrayElement_setNeedsUpdate,ze.prototype._setValue_arrayElement_setMatrixWorldNeedsUpdate],[ze.prototype._setValue_fromArray,ze.prototype._setValue_fromArray_setNeedsUpdate,ze.prototype._setValue_fromArray_setMatrixWorldNeedsUpdate]];var sA=new Float32Array(1);var uf=class extends al{constructor(t=10,e=10,n=4473924,r=8947848){n=new qt(n),r=new qt(r);let s=e/2,a=t/e,l=t/2,u=[],h=[];for(let p=0,g=0,x=-l;p<=e;p++,x+=a){u.push(-l,0,x,l,0,x),u.push(x,0,-l,x,0,l);let b=p===s?n:r;b.toArray(h,g),g+=3,b.toArray(h,g),g+=3,b.toArray(h,g),g+=3,b.toArray(h,g),g+=3}let d=new Ue;d.setAttribute("position",new oe(u,3)),d.setAttribute("color",new oe(h,3));let f=new ca({vertexColors:!0,toneMapped:!1});super(d,f),this.type="GridHelper"}dispose(){this.geometry.dispose(),this.material.dispose()}};function If(i,t,e,n){let r=Q1(n);switch(e){case Sf:return i*t;case Nl:return i*t/r.components*r.byteLength;case Ol:return i*t/r.components*r.byteLength;case wf:return i*t*2/r.components*r.byteLength;case kl:return i*t*2/r.components*r.byteLength;case Mf:return i*t*3/r.components*r.byteLength;case xn:return i*t*4/r.components*r.byteLength;case Bl:return i*t*4/r.components*r.byteLength;case Ma:case wa:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*8;case Ea:case Ta:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*16;case Vl:case Gl:return Math.max(i,16)*Math.max(t,8)/4;case zl:case Hl:return Math.max(i,8)*Math.max(t,8)/2;case Wl:case Xl:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*8;case ql:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*16;case $l:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*16;case Yl:return Math.floor((i+4)/5)*Math.floor((t+3)/4)*16;case jl:return Math.floor((i+4)/5)*Math.floor((t+4)/5)*16;case Zl:return Math.floor((i+5)/6)*Math.floor((t+4)/5)*16;case Jl:return Math.floor((i+5)/6)*Math.floor((t+5)/6)*16;case Kl:return Math.floor((i+7)/8)*Math.floor((t+4)/5)*16;case Ql:return Math.floor((i+7)/8)*Math.floor((t+5)/6)*16;case th:return Math.floor((i+7)/8)*Math.floor((t+7)/8)*16;case eh:return Math.floor((i+9)/10)*Math.floor((t+4)/5)*16;case nh:return Math.floor((i+9)/10)*Math.floor((t+5)/6)*16;case ih:return Math.floor((i+9)/10)*Math.floor((t+7)/8)*16;case rh:return Math.floor((i+9)/10)*Math.floor((t+9)/10)*16;case sh:return Math.floor((i+11)/12)*Math.floor((t+9)/10)*16;case oh:return Math.floor((i+11)/12)*Math.floor((t+11)/12)*16;case ah:case ch:case lh:return Math.ceil(i/4)*Math.ceil(t/4)*16;case hh:case uh:return Math.ceil(i/4)*Math.ceil(t/4)*8;case fh:case dh:return Math.ceil(i/4)*Math.ceil(t/4)*16}throw new Error(`Unable to determine texture byte length for ${e} format.`)}function Q1(i){switch(i){case Ci:case vf:return{byteLength:1,components:1};case io:case yf:case ro:return{byteLength:2,components:1};case Ll:case Ul:return{byteLength:2,components:4};case Ir:case Fl:case Ri:return{byteLength:4,components:1};case xf:case bf:return{byteLength:4,components:3}}throw new Error(`Unknown texture type ${i}.`)}typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("register",{detail:{revision:"180"}}));typeof window<"u"&&(window.__THREE__?console.warn("WARNING: Multiple instances of Three.js being imported."):window.__THREE__="180");function Fg(){let i=null,t=!1,e=null,n=null;function r(s,a){e(s,a),n=i.requestAnimationFrame(r)}return{start:function(){t!==!0&&e!==null&&(n=i.requestAnimationFrame(r),t=!0)},stop:function(){i.cancelAnimationFrame(n),t=!1},setAnimationLoop:function(s){e=s},setContext:function(s){i=s}}}function eb(i){let t=new WeakMap;function e(l,u){let h=l.array,d=l.usage,f=h.byteLength,p=i.createBuffer();i.bindBuffer(u,p),i.bufferData(u,h,d),l.onUploadCallback();let g;if(h instanceof Float32Array)g=i.FLOAT;else if(typeof Float16Array<"u"&&h instanceof Float16Array)g=i.HALF_FLOAT;else if(h instanceof Uint16Array)l.isFloat16BufferAttribute?g=i.HALF_FLOAT:g=i.UNSIGNED_SHORT;else if(h instanceof Int16Array)g=i.SHORT;else if(h instanceof Uint32Array)g=i.UNSIGNED_INT;else if(h instanceof Int32Array)g=i.INT;else if(h instanceof Int8Array)g=i.BYTE;else if(h instanceof Uint8Array)g=i.UNSIGNED_BYTE;else if(h instanceof Uint8ClampedArray)g=i.UNSIGNED_BYTE;else throw new Error("THREE.WebGLAttributes: Unsupported buffer data format: "+h);return{buffer:p,type:g,bytesPerElement:h.BYTES_PER_ELEMENT,version:l.version,size:f}}function n(l,u,h){let d=u.array,f=u.updateRanges;if(i.bindBuffer(h,l),f.length===0)i.bufferSubData(h,0,d);else{f.sort((g,x)=>g.start-x.start);let p=0;for(let g=1;g<f.length;g++){let x=f[p],b=f[g];b.start<=x.start+x.count+1?x.count=Math.max(x.count,b.start+b.count-x.start):(++p,f[p]=b)}f.length=p+1;for(let g=0,x=f.length;g<x;g++){let b=f[g];i.bufferSubData(h,b.start*d.BYTES_PER_ELEMENT,d,b.start,b.count)}u.clearUpdateRanges()}u.onUploadCallback()}function r(l){return l.isInterleavedBufferAttribute&&(l=l.data),t.get(l)}function s(l){l.isInterleavedBufferAttribute&&(l=l.data);let u=t.get(l);u&&(i.deleteBuffer(u.buffer),t.delete(l))}function a(l,u){if(l.isInterleavedBufferAttribute&&(l=l.data),l.isGLBufferAttribute){let d=t.get(l);(!d||d.version<l.version)&&t.set(l,{buffer:l.buffer,type:l.type,bytesPerElement:l.elementSize,version:l.version});return}let h=t.get(l);if(h===void 0)t.set(l,e(l,u));else if(h.version<l.version){if(h.size!==l.array.byteLength)throw new Error("THREE.WebGLAttributes: The size of the buffer attribute's array buffer does not match the original size. Resizing buffer attributes is not supported.");n(h.buffer,l,u),h.version=l.version}}return{get:r,remove:s,update:a}}var nb=`#ifdef USE_ALPHAHASH
	if ( diffuseColor.a < getAlphaHashThreshold( vPosition ) ) discard;
#endif`,ib=`#ifdef USE_ALPHAHASH
	const float ALPHA_HASH_SCALE = 0.05;
	float hash2D( vec2 value ) {
		return fract( 1.0e4 * sin( 17.0 * value.x + 0.1 * value.y ) * ( 0.1 + abs( sin( 13.0 * value.y + value.x ) ) ) );
	}
	float hash3D( vec3 value ) {
		return hash2D( vec2( hash2D( value.xy ), value.z ) );
	}
	float getAlphaHashThreshold( vec3 position ) {
		float maxDeriv = max(
			length( dFdx( position.xyz ) ),
			length( dFdy( position.xyz ) )
		);
		float pixScale = 1.0 / ( ALPHA_HASH_SCALE * maxDeriv );
		vec2 pixScales = vec2(
			exp2( floor( log2( pixScale ) ) ),
			exp2( ceil( log2( pixScale ) ) )
		);
		vec2 alpha = vec2(
			hash3D( floor( pixScales.x * position.xyz ) ),
			hash3D( floor( pixScales.y * position.xyz ) )
		);
		float lerpFactor = fract( log2( pixScale ) );
		float x = ( 1.0 - lerpFactor ) * alpha.x + lerpFactor * alpha.y;
		float a = min( lerpFactor, 1.0 - lerpFactor );
		vec3 cases = vec3(
			x * x / ( 2.0 * a * ( 1.0 - a ) ),
			( x - 0.5 * a ) / ( 1.0 - a ),
			1.0 - ( ( 1.0 - x ) * ( 1.0 - x ) / ( 2.0 * a * ( 1.0 - a ) ) )
		);
		float threshold = ( x < ( 1.0 - a ) )
			? ( ( x < a ) ? cases.x : cases.y )
			: cases.z;
		return clamp( threshold , 1.0e-6, 1.0 );
	}
#endif`,rb=`#ifdef USE_ALPHAMAP
	diffuseColor.a *= texture2D( alphaMap, vAlphaMapUv ).g;
#endif`,sb=`#ifdef USE_ALPHAMAP
	uniform sampler2D alphaMap;
#endif`,ob=`#ifdef USE_ALPHATEST
	#ifdef ALPHA_TO_COVERAGE
	diffuseColor.a = smoothstep( alphaTest, alphaTest + fwidth( diffuseColor.a ), diffuseColor.a );
	if ( diffuseColor.a == 0.0 ) discard;
	#else
	if ( diffuseColor.a < alphaTest ) discard;
	#endif
#endif`,ab=`#ifdef USE_ALPHATEST
	uniform float alphaTest;
#endif`,cb=`#ifdef USE_AOMAP
	float ambientOcclusion = ( texture2D( aoMap, vAoMapUv ).r - 1.0 ) * aoMapIntensity + 1.0;
	reflectedLight.indirectDiffuse *= ambientOcclusion;
	#if defined( USE_CLEARCOAT ) 
		clearcoatSpecularIndirect *= ambientOcclusion;
	#endif
	#if defined( USE_SHEEN ) 
		sheenSpecularIndirect *= ambientOcclusion;
	#endif
	#if defined( USE_ENVMAP ) && defined( STANDARD )
		float dotNV = saturate( dot( geometryNormal, geometryViewDir ) );
		reflectedLight.indirectSpecular *= computeSpecularOcclusion( dotNV, ambientOcclusion, material.roughness );
	#endif
#endif`,lb=`#ifdef USE_AOMAP
	uniform sampler2D aoMap;
	uniform float aoMapIntensity;
#endif`,hb=`#ifdef USE_BATCHING
	#if ! defined( GL_ANGLE_multi_draw )
	#define gl_DrawID _gl_DrawID
	uniform int _gl_DrawID;
	#endif
	uniform highp sampler2D batchingTexture;
	uniform highp usampler2D batchingIdTexture;
	mat4 getBatchingMatrix( const in float i ) {
		int size = textureSize( batchingTexture, 0 ).x;
		int j = int( i ) * 4;
		int x = j % size;
		int y = j / size;
		vec4 v1 = texelFetch( batchingTexture, ivec2( x, y ), 0 );
		vec4 v2 = texelFetch( batchingTexture, ivec2( x + 1, y ), 0 );
		vec4 v3 = texelFetch( batchingTexture, ivec2( x + 2, y ), 0 );
		vec4 v4 = texelFetch( batchingTexture, ivec2( x + 3, y ), 0 );
		return mat4( v1, v2, v3, v4 );
	}
	float getIndirectIndex( const in int i ) {
		int size = textureSize( batchingIdTexture, 0 ).x;
		int x = i % size;
		int y = i / size;
		return float( texelFetch( batchingIdTexture, ivec2( x, y ), 0 ).r );
	}
#endif
#ifdef USE_BATCHING_COLOR
	uniform sampler2D batchingColorTexture;
	vec3 getBatchingColor( const in float i ) {
		int size = textureSize( batchingColorTexture, 0 ).x;
		int j = int( i );
		int x = j % size;
		int y = j / size;
		return texelFetch( batchingColorTexture, ivec2( x, y ), 0 ).rgb;
	}
#endif`,ub=`#ifdef USE_BATCHING
	mat4 batchingMatrix = getBatchingMatrix( getIndirectIndex( gl_DrawID ) );
#endif`,fb=`vec3 transformed = vec3( position );
#ifdef USE_ALPHAHASH
	vPosition = vec3( position );
#endif`,db=`vec3 objectNormal = vec3( normal );
#ifdef USE_TANGENT
	vec3 objectTangent = vec3( tangent.xyz );
#endif`,pb=`float G_BlinnPhong_Implicit( ) {
	return 0.25;
}
float D_BlinnPhong( const in float shininess, const in float dotNH ) {
	return RECIPROCAL_PI * ( shininess * 0.5 + 1.0 ) * pow( dotNH, shininess );
}
vec3 BRDF_BlinnPhong( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, const in vec3 specularColor, const in float shininess ) {
	vec3 halfDir = normalize( lightDir + viewDir );
	float dotNH = saturate( dot( normal, halfDir ) );
	float dotVH = saturate( dot( viewDir, halfDir ) );
	vec3 F = F_Schlick( specularColor, 1.0, dotVH );
	float G = G_BlinnPhong_Implicit( );
	float D = D_BlinnPhong( shininess, dotNH );
	return F * ( G * D );
} // validated`,mb=`#ifdef USE_IRIDESCENCE
	const mat3 XYZ_TO_REC709 = mat3(
		 3.2404542, -0.9692660,  0.0556434,
		-1.5371385,  1.8760108, -0.2040259,
		-0.4985314,  0.0415560,  1.0572252
	);
	vec3 Fresnel0ToIor( vec3 fresnel0 ) {
		vec3 sqrtF0 = sqrt( fresnel0 );
		return ( vec3( 1.0 ) + sqrtF0 ) / ( vec3( 1.0 ) - sqrtF0 );
	}
	vec3 IorToFresnel0( vec3 transmittedIor, float incidentIor ) {
		return pow2( ( transmittedIor - vec3( incidentIor ) ) / ( transmittedIor + vec3( incidentIor ) ) );
	}
	float IorToFresnel0( float transmittedIor, float incidentIor ) {
		return pow2( ( transmittedIor - incidentIor ) / ( transmittedIor + incidentIor ));
	}
	vec3 evalSensitivity( float OPD, vec3 shift ) {
		float phase = 2.0 * PI * OPD * 1.0e-9;
		vec3 val = vec3( 5.4856e-13, 4.4201e-13, 5.2481e-13 );
		vec3 pos = vec3( 1.6810e+06, 1.7953e+06, 2.2084e+06 );
		vec3 var = vec3( 4.3278e+09, 9.3046e+09, 6.6121e+09 );
		vec3 xyz = val * sqrt( 2.0 * PI * var ) * cos( pos * phase + shift ) * exp( - pow2( phase ) * var );
		xyz.x += 9.7470e-14 * sqrt( 2.0 * PI * 4.5282e+09 ) * cos( 2.2399e+06 * phase + shift[ 0 ] ) * exp( - 4.5282e+09 * pow2( phase ) );
		xyz /= 1.0685e-7;
		vec3 rgb = XYZ_TO_REC709 * xyz;
		return rgb;
	}
	vec3 evalIridescence( float outsideIOR, float eta2, float cosTheta1, float thinFilmThickness, vec3 baseF0 ) {
		vec3 I;
		float iridescenceIOR = mix( outsideIOR, eta2, smoothstep( 0.0, 0.03, thinFilmThickness ) );
		float sinTheta2Sq = pow2( outsideIOR / iridescenceIOR ) * ( 1.0 - pow2( cosTheta1 ) );
		float cosTheta2Sq = 1.0 - sinTheta2Sq;
		if ( cosTheta2Sq < 0.0 ) {
			return vec3( 1.0 );
		}
		float cosTheta2 = sqrt( cosTheta2Sq );
		float R0 = IorToFresnel0( iridescenceIOR, outsideIOR );
		float R12 = F_Schlick( R0, 1.0, cosTheta1 );
		float T121 = 1.0 - R12;
		float phi12 = 0.0;
		if ( iridescenceIOR < outsideIOR ) phi12 = PI;
		float phi21 = PI - phi12;
		vec3 baseIOR = Fresnel0ToIor( clamp( baseF0, 0.0, 0.9999 ) );		vec3 R1 = IorToFresnel0( baseIOR, iridescenceIOR );
		vec3 R23 = F_Schlick( R1, 1.0, cosTheta2 );
		vec3 phi23 = vec3( 0.0 );
		if ( baseIOR[ 0 ] < iridescenceIOR ) phi23[ 0 ] = PI;
		if ( baseIOR[ 1 ] < iridescenceIOR ) phi23[ 1 ] = PI;
		if ( baseIOR[ 2 ] < iridescenceIOR ) phi23[ 2 ] = PI;
		float OPD = 2.0 * iridescenceIOR * thinFilmThickness * cosTheta2;
		vec3 phi = vec3( phi21 ) + phi23;
		vec3 R123 = clamp( R12 * R23, 1e-5, 0.9999 );
		vec3 r123 = sqrt( R123 );
		vec3 Rs = pow2( T121 ) * R23 / ( vec3( 1.0 ) - R123 );
		vec3 C0 = R12 + Rs;
		I = C0;
		vec3 Cm = Rs - T121;
		for ( int m = 1; m <= 2; ++ m ) {
			Cm *= r123;
			vec3 Sm = 2.0 * evalSensitivity( float( m ) * OPD, float( m ) * phi );
			I += Cm * Sm;
		}
		return max( I, vec3( 0.0 ) );
	}
#endif`,gb=`#ifdef USE_BUMPMAP
	uniform sampler2D bumpMap;
	uniform float bumpScale;
	vec2 dHdxy_fwd() {
		vec2 dSTdx = dFdx( vBumpMapUv );
		vec2 dSTdy = dFdy( vBumpMapUv );
		float Hll = bumpScale * texture2D( bumpMap, vBumpMapUv ).x;
		float dBx = bumpScale * texture2D( bumpMap, vBumpMapUv + dSTdx ).x - Hll;
		float dBy = bumpScale * texture2D( bumpMap, vBumpMapUv + dSTdy ).x - Hll;
		return vec2( dBx, dBy );
	}
	vec3 perturbNormalArb( vec3 surf_pos, vec3 surf_norm, vec2 dHdxy, float faceDirection ) {
		vec3 vSigmaX = normalize( dFdx( surf_pos.xyz ) );
		vec3 vSigmaY = normalize( dFdy( surf_pos.xyz ) );
		vec3 vN = surf_norm;
		vec3 R1 = cross( vSigmaY, vN );
		vec3 R2 = cross( vN, vSigmaX );
		float fDet = dot( vSigmaX, R1 ) * faceDirection;
		vec3 vGrad = sign( fDet ) * ( dHdxy.x * R1 + dHdxy.y * R2 );
		return normalize( abs( fDet ) * surf_norm - vGrad );
	}
#endif`,_b=`#if NUM_CLIPPING_PLANES > 0
	vec4 plane;
	#ifdef ALPHA_TO_COVERAGE
		float distanceToPlane, distanceGradient;
		float clipOpacity = 1.0;
		#pragma unroll_loop_start
		for ( int i = 0; i < UNION_CLIPPING_PLANES; i ++ ) {
			plane = clippingPlanes[ i ];
			distanceToPlane = - dot( vClipPosition, plane.xyz ) + plane.w;
			distanceGradient = fwidth( distanceToPlane ) / 2.0;
			clipOpacity *= smoothstep( - distanceGradient, distanceGradient, distanceToPlane );
			if ( clipOpacity == 0.0 ) discard;
		}
		#pragma unroll_loop_end
		#if UNION_CLIPPING_PLANES < NUM_CLIPPING_PLANES
			float unionClipOpacity = 1.0;
			#pragma unroll_loop_start
			for ( int i = UNION_CLIPPING_PLANES; i < NUM_CLIPPING_PLANES; i ++ ) {
				plane = clippingPlanes[ i ];
				distanceToPlane = - dot( vClipPosition, plane.xyz ) + plane.w;
				distanceGradient = fwidth( distanceToPlane ) / 2.0;
				unionClipOpacity *= 1.0 - smoothstep( - distanceGradient, distanceGradient, distanceToPlane );
			}
			#pragma unroll_loop_end
			clipOpacity *= 1.0 - unionClipOpacity;
		#endif
		diffuseColor.a *= clipOpacity;
		if ( diffuseColor.a == 0.0 ) discard;
	#else
		#pragma unroll_loop_start
		for ( int i = 0; i < UNION_CLIPPING_PLANES; i ++ ) {
			plane = clippingPlanes[ i ];
			if ( dot( vClipPosition, plane.xyz ) > plane.w ) discard;
		}
		#pragma unroll_loop_end
		#if UNION_CLIPPING_PLANES < NUM_CLIPPING_PLANES
			bool clipped = true;
			#pragma unroll_loop_start
			for ( int i = UNION_CLIPPING_PLANES; i < NUM_CLIPPING_PLANES; i ++ ) {
				plane = clippingPlanes[ i ];
				clipped = ( dot( vClipPosition, plane.xyz ) > plane.w ) && clipped;
			}
			#pragma unroll_loop_end
			if ( clipped ) discard;
		#endif
	#endif
#endif`,vb=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
	uniform vec4 clippingPlanes[ NUM_CLIPPING_PLANES ];
#endif`,yb=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
#endif`,xb=`#if NUM_CLIPPING_PLANES > 0
	vClipPosition = - mvPosition.xyz;
#endif`,bb=`#if defined( USE_COLOR_ALPHA )
	diffuseColor *= vColor;
#elif defined( USE_COLOR )
	diffuseColor.rgb *= vColor;
#endif`,Sb=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR )
	varying vec3 vColor;
#endif`,Mb=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR ) || defined( USE_INSTANCING_COLOR ) || defined( USE_BATCHING_COLOR )
	varying vec3 vColor;
#endif`,wb=`#if defined( USE_COLOR_ALPHA )
	vColor = vec4( 1.0 );
#elif defined( USE_COLOR ) || defined( USE_INSTANCING_COLOR ) || defined( USE_BATCHING_COLOR )
	vColor = vec3( 1.0 );
#endif
#ifdef USE_COLOR
	vColor *= color;
#endif
#ifdef USE_INSTANCING_COLOR
	vColor.xyz *= instanceColor.xyz;
#endif
#ifdef USE_BATCHING_COLOR
	vec3 batchingColor = getBatchingColor( getIndirectIndex( gl_DrawID ) );
	vColor.xyz *= batchingColor.xyz;
#endif`,Eb=`#define PI 3.141592653589793
#define PI2 6.283185307179586
#define PI_HALF 1.5707963267948966
#define RECIPROCAL_PI 0.3183098861837907
#define RECIPROCAL_PI2 0.15915494309189535
#define EPSILON 1e-6
#ifndef saturate
#define saturate( a ) clamp( a, 0.0, 1.0 )
#endif
#define whiteComplement( a ) ( 1.0 - saturate( a ) )
float pow2( const in float x ) { return x*x; }
vec3 pow2( const in vec3 x ) { return x*x; }
float pow3( const in float x ) { return x*x*x; }
float pow4( const in float x ) { float x2 = x*x; return x2*x2; }
float max3( const in vec3 v ) { return max( max( v.x, v.y ), v.z ); }
float average( const in vec3 v ) { return dot( v, vec3( 0.3333333 ) ); }
highp float rand( const in vec2 uv ) {
	const highp float a = 12.9898, b = 78.233, c = 43758.5453;
	highp float dt = dot( uv.xy, vec2( a,b ) ), sn = mod( dt, PI );
	return fract( sin( sn ) * c );
}
#ifdef HIGH_PRECISION
	float precisionSafeLength( vec3 v ) { return length( v ); }
#else
	float precisionSafeLength( vec3 v ) {
		float maxComponent = max3( abs( v ) );
		return length( v / maxComponent ) * maxComponent;
	}
#endif
struct IncidentLight {
	vec3 color;
	vec3 direction;
	bool visible;
};
struct ReflectedLight {
	vec3 directDiffuse;
	vec3 directSpecular;
	vec3 indirectDiffuse;
	vec3 indirectSpecular;
};
#ifdef USE_ALPHAHASH
	varying vec3 vPosition;
#endif
vec3 transformDirection( in vec3 dir, in mat4 matrix ) {
	return normalize( ( matrix * vec4( dir, 0.0 ) ).xyz );
}
vec3 inverseTransformDirection( in vec3 dir, in mat4 matrix ) {
	return normalize( ( vec4( dir, 0.0 ) * matrix ).xyz );
}
mat3 transposeMat3( const in mat3 m ) {
	mat3 tmp;
	tmp[ 0 ] = vec3( m[ 0 ].x, m[ 1 ].x, m[ 2 ].x );
	tmp[ 1 ] = vec3( m[ 0 ].y, m[ 1 ].y, m[ 2 ].y );
	tmp[ 2 ] = vec3( m[ 0 ].z, m[ 1 ].z, m[ 2 ].z );
	return tmp;
}
bool isPerspectiveMatrix( mat4 m ) {
	return m[ 2 ][ 3 ] == - 1.0;
}
vec2 equirectUv( in vec3 dir ) {
	float u = atan( dir.z, dir.x ) * RECIPROCAL_PI2 + 0.5;
	float v = asin( clamp( dir.y, - 1.0, 1.0 ) ) * RECIPROCAL_PI + 0.5;
	return vec2( u, v );
}
vec3 BRDF_Lambert( const in vec3 diffuseColor ) {
	return RECIPROCAL_PI * diffuseColor;
}
vec3 F_Schlick( const in vec3 f0, const in float f90, const in float dotVH ) {
	float fresnel = exp2( ( - 5.55473 * dotVH - 6.98316 ) * dotVH );
	return f0 * ( 1.0 - fresnel ) + ( f90 * fresnel );
}
float F_Schlick( const in float f0, const in float f90, const in float dotVH ) {
	float fresnel = exp2( ( - 5.55473 * dotVH - 6.98316 ) * dotVH );
	return f0 * ( 1.0 - fresnel ) + ( f90 * fresnel );
} // validated`,Tb=`#ifdef ENVMAP_TYPE_CUBE_UV
	#define cubeUV_minMipLevel 4.0
	#define cubeUV_minTileSize 16.0
	float getFace( vec3 direction ) {
		vec3 absDirection = abs( direction );
		float face = - 1.0;
		if ( absDirection.x > absDirection.z ) {
			if ( absDirection.x > absDirection.y )
				face = direction.x > 0.0 ? 0.0 : 3.0;
			else
				face = direction.y > 0.0 ? 1.0 : 4.0;
		} else {
			if ( absDirection.z > absDirection.y )
				face = direction.z > 0.0 ? 2.0 : 5.0;
			else
				face = direction.y > 0.0 ? 1.0 : 4.0;
		}
		return face;
	}
	vec2 getUV( vec3 direction, float face ) {
		vec2 uv;
		if ( face == 0.0 ) {
			uv = vec2( direction.z, direction.y ) / abs( direction.x );
		} else if ( face == 1.0 ) {
			uv = vec2( - direction.x, - direction.z ) / abs( direction.y );
		} else if ( face == 2.0 ) {
			uv = vec2( - direction.x, direction.y ) / abs( direction.z );
		} else if ( face == 3.0 ) {
			uv = vec2( - direction.z, direction.y ) / abs( direction.x );
		} else if ( face == 4.0 ) {
			uv = vec2( - direction.x, direction.z ) / abs( direction.y );
		} else {
			uv = vec2( direction.x, direction.y ) / abs( direction.z );
		}
		return 0.5 * ( uv + 1.0 );
	}
	vec3 bilinearCubeUV( sampler2D envMap, vec3 direction, float mipInt ) {
		float face = getFace( direction );
		float filterInt = max( cubeUV_minMipLevel - mipInt, 0.0 );
		mipInt = max( mipInt, cubeUV_minMipLevel );
		float faceSize = exp2( mipInt );
		highp vec2 uv = getUV( direction, face ) * ( faceSize - 2.0 ) + 1.0;
		if ( face > 2.0 ) {
			uv.y += faceSize;
			face -= 3.0;
		}
		uv.x += face * faceSize;
		uv.x += filterInt * 3.0 * cubeUV_minTileSize;
		uv.y += 4.0 * ( exp2( CUBEUV_MAX_MIP ) - faceSize );
		uv.x *= CUBEUV_TEXEL_WIDTH;
		uv.y *= CUBEUV_TEXEL_HEIGHT;
		#ifdef texture2DGradEXT
			return texture2DGradEXT( envMap, uv, vec2( 0.0 ), vec2( 0.0 ) ).rgb;
		#else
			return texture2D( envMap, uv ).rgb;
		#endif
	}
	#define cubeUV_r0 1.0
	#define cubeUV_m0 - 2.0
	#define cubeUV_r1 0.8
	#define cubeUV_m1 - 1.0
	#define cubeUV_r4 0.4
	#define cubeUV_m4 2.0
	#define cubeUV_r5 0.305
	#define cubeUV_m5 3.0
	#define cubeUV_r6 0.21
	#define cubeUV_m6 4.0
	float roughnessToMip( float roughness ) {
		float mip = 0.0;
		if ( roughness >= cubeUV_r1 ) {
			mip = ( cubeUV_r0 - roughness ) * ( cubeUV_m1 - cubeUV_m0 ) / ( cubeUV_r0 - cubeUV_r1 ) + cubeUV_m0;
		} else if ( roughness >= cubeUV_r4 ) {
			mip = ( cubeUV_r1 - roughness ) * ( cubeUV_m4 - cubeUV_m1 ) / ( cubeUV_r1 - cubeUV_r4 ) + cubeUV_m1;
		} else if ( roughness >= cubeUV_r5 ) {
			mip = ( cubeUV_r4 - roughness ) * ( cubeUV_m5 - cubeUV_m4 ) / ( cubeUV_r4 - cubeUV_r5 ) + cubeUV_m4;
		} else if ( roughness >= cubeUV_r6 ) {
			mip = ( cubeUV_r5 - roughness ) * ( cubeUV_m6 - cubeUV_m5 ) / ( cubeUV_r5 - cubeUV_r6 ) + cubeUV_m5;
		} else {
			mip = - 2.0 * log2( 1.16 * roughness );		}
		return mip;
	}
	vec4 textureCubeUV( sampler2D envMap, vec3 sampleDir, float roughness ) {
		float mip = clamp( roughnessToMip( roughness ), cubeUV_m0, CUBEUV_MAX_MIP );
		float mipF = fract( mip );
		float mipInt = floor( mip );
		vec3 color0 = bilinearCubeUV( envMap, sampleDir, mipInt );
		if ( mipF == 0.0 ) {
			return vec4( color0, 1.0 );
		} else {
			vec3 color1 = bilinearCubeUV( envMap, sampleDir, mipInt + 1.0 );
			return vec4( mix( color0, color1, mipF ), 1.0 );
		}
	}
#endif`,Ab=`vec3 transformedNormal = objectNormal;
#ifdef USE_TANGENT
	vec3 transformedTangent = objectTangent;
#endif
#ifdef USE_BATCHING
	mat3 bm = mat3( batchingMatrix );
	transformedNormal /= vec3( dot( bm[ 0 ], bm[ 0 ] ), dot( bm[ 1 ], bm[ 1 ] ), dot( bm[ 2 ], bm[ 2 ] ) );
	transformedNormal = bm * transformedNormal;
	#ifdef USE_TANGENT
		transformedTangent = bm * transformedTangent;
	#endif
#endif
#ifdef USE_INSTANCING
	mat3 im = mat3( instanceMatrix );
	transformedNormal /= vec3( dot( im[ 0 ], im[ 0 ] ), dot( im[ 1 ], im[ 1 ] ), dot( im[ 2 ], im[ 2 ] ) );
	transformedNormal = im * transformedNormal;
	#ifdef USE_TANGENT
		transformedTangent = im * transformedTangent;
	#endif
#endif
transformedNormal = normalMatrix * transformedNormal;
#ifdef FLIP_SIDED
	transformedNormal = - transformedNormal;
#endif
#ifdef USE_TANGENT
	transformedTangent = ( modelViewMatrix * vec4( transformedTangent, 0.0 ) ).xyz;
	#ifdef FLIP_SIDED
		transformedTangent = - transformedTangent;
	#endif
#endif`,Cb=`#ifdef USE_DISPLACEMENTMAP
	uniform sampler2D displacementMap;
	uniform float displacementScale;
	uniform float displacementBias;
#endif`,Rb=`#ifdef USE_DISPLACEMENTMAP
	transformed += normalize( objectNormal ) * ( texture2D( displacementMap, vDisplacementMapUv ).x * displacementScale + displacementBias );
#endif`,Pb=`#ifdef USE_EMISSIVEMAP
	vec4 emissiveColor = texture2D( emissiveMap, vEmissiveMapUv );
	#ifdef DECODE_VIDEO_TEXTURE_EMISSIVE
		emissiveColor = sRGBTransferEOTF( emissiveColor );
	#endif
	totalEmissiveRadiance *= emissiveColor.rgb;
#endif`,Ib=`#ifdef USE_EMISSIVEMAP
	uniform sampler2D emissiveMap;
#endif`,Db="gl_FragColor = linearToOutputTexel( gl_FragColor );",Fb=`vec4 LinearTransferOETF( in vec4 value ) {
	return value;
}
vec4 sRGBTransferEOTF( in vec4 value ) {
	return vec4( mix( pow( value.rgb * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), value.rgb * 0.0773993808, vec3( lessThanEqual( value.rgb, vec3( 0.04045 ) ) ) ), value.a );
}
vec4 sRGBTransferOETF( in vec4 value ) {
	return vec4( mix( pow( value.rgb, vec3( 0.41666 ) ) * 1.055 - vec3( 0.055 ), value.rgb * 12.92, vec3( lessThanEqual( value.rgb, vec3( 0.0031308 ) ) ) ), value.a );
}`,Lb=`#ifdef USE_ENVMAP
	#ifdef ENV_WORLDPOS
		vec3 cameraToFrag;
		if ( isOrthographic ) {
			cameraToFrag = normalize( vec3( - viewMatrix[ 0 ][ 2 ], - viewMatrix[ 1 ][ 2 ], - viewMatrix[ 2 ][ 2 ] ) );
		} else {
			cameraToFrag = normalize( vWorldPosition - cameraPosition );
		}
		vec3 worldNormal = inverseTransformDirection( normal, viewMatrix );
		#ifdef ENVMAP_MODE_REFLECTION
			vec3 reflectVec = reflect( cameraToFrag, worldNormal );
		#else
			vec3 reflectVec = refract( cameraToFrag, worldNormal, refractionRatio );
		#endif
	#else
		vec3 reflectVec = vReflect;
	#endif
	#ifdef ENVMAP_TYPE_CUBE
		vec4 envColor = textureCube( envMap, envMapRotation * vec3( flipEnvMap * reflectVec.x, reflectVec.yz ) );
	#else
		vec4 envColor = vec4( 0.0 );
	#endif
	#ifdef ENVMAP_BLENDING_MULTIPLY
		outgoingLight = mix( outgoingLight, outgoingLight * envColor.xyz, specularStrength * reflectivity );
	#elif defined( ENVMAP_BLENDING_MIX )
		outgoingLight = mix( outgoingLight, envColor.xyz, specularStrength * reflectivity );
	#elif defined( ENVMAP_BLENDING_ADD )
		outgoingLight += envColor.xyz * specularStrength * reflectivity;
	#endif
#endif`,Ub=`#ifdef USE_ENVMAP
	uniform float envMapIntensity;
	uniform float flipEnvMap;
	uniform mat3 envMapRotation;
	#ifdef ENVMAP_TYPE_CUBE
		uniform samplerCube envMap;
	#else
		uniform sampler2D envMap;
	#endif
	
#endif`,Nb=`#ifdef USE_ENVMAP
	uniform float reflectivity;
	#if defined( USE_BUMPMAP ) || defined( USE_NORMALMAP ) || defined( PHONG ) || defined( LAMBERT )
		#define ENV_WORLDPOS
	#endif
	#ifdef ENV_WORLDPOS
		varying vec3 vWorldPosition;
		uniform float refractionRatio;
	#else
		varying vec3 vReflect;
	#endif
#endif`,Ob=`#ifdef USE_ENVMAP
	#if defined( USE_BUMPMAP ) || defined( USE_NORMALMAP ) || defined( PHONG ) || defined( LAMBERT )
		#define ENV_WORLDPOS
	#endif
	#ifdef ENV_WORLDPOS
		
		varying vec3 vWorldPosition;
	#else
		varying vec3 vReflect;
		uniform float refractionRatio;
	#endif
#endif`,kb=`#ifdef USE_ENVMAP
	#ifdef ENV_WORLDPOS
		vWorldPosition = worldPosition.xyz;
	#else
		vec3 cameraToVertex;
		if ( isOrthographic ) {
			cameraToVertex = normalize( vec3( - viewMatrix[ 0 ][ 2 ], - viewMatrix[ 1 ][ 2 ], - viewMatrix[ 2 ][ 2 ] ) );
		} else {
			cameraToVertex = normalize( worldPosition.xyz - cameraPosition );
		}
		vec3 worldNormal = inverseTransformDirection( transformedNormal, viewMatrix );
		#ifdef ENVMAP_MODE_REFLECTION
			vReflect = reflect( cameraToVertex, worldNormal );
		#else
			vReflect = refract( cameraToVertex, worldNormal, refractionRatio );
		#endif
	#endif
#endif`,Bb=`#ifdef USE_FOG
	vFogDepth = - mvPosition.z;
#endif`,zb=`#ifdef USE_FOG
	varying float vFogDepth;
#endif`,Vb=`#ifdef USE_FOG
	#ifdef FOG_EXP2
		float fogFactor = 1.0 - exp( - fogDensity * fogDensity * vFogDepth * vFogDepth );
	#else
		float fogFactor = smoothstep( fogNear, fogFar, vFogDepth );
	#endif
	gl_FragColor.rgb = mix( gl_FragColor.rgb, fogColor, fogFactor );
#endif`,Hb=`#ifdef USE_FOG
	uniform vec3 fogColor;
	varying float vFogDepth;
	#ifdef FOG_EXP2
		uniform float fogDensity;
	#else
		uniform float fogNear;
		uniform float fogFar;
	#endif
#endif`,Gb=`#ifdef USE_GRADIENTMAP
	uniform sampler2D gradientMap;
#endif
vec3 getGradientIrradiance( vec3 normal, vec3 lightDirection ) {
	float dotNL = dot( normal, lightDirection );
	vec2 coord = vec2( dotNL * 0.5 + 0.5, 0.0 );
	#ifdef USE_GRADIENTMAP
		return vec3( texture2D( gradientMap, coord ).r );
	#else
		vec2 fw = fwidth( coord ) * 0.5;
		return mix( vec3( 0.7 ), vec3( 1.0 ), smoothstep( 0.7 - fw.x, 0.7 + fw.x, coord.x ) );
	#endif
}`,Wb=`#ifdef USE_LIGHTMAP
	uniform sampler2D lightMap;
	uniform float lightMapIntensity;
#endif`,Xb=`LambertMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularStrength = specularStrength;`,qb=`varying vec3 vViewPosition;
struct LambertMaterial {
	vec3 diffuseColor;
	float specularStrength;
};
void RE_Direct_Lambert( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in LambertMaterial material, inout ReflectedLight reflectedLight ) {
	float dotNL = saturate( dot( geometryNormal, directLight.direction ) );
	vec3 irradiance = dotNL * directLight.color;
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectDiffuse_Lambert( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in LambertMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
#define RE_Direct				RE_Direct_Lambert
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Lambert`,$b=`uniform bool receiveShadow;
uniform vec3 ambientLightColor;
#if defined( USE_LIGHT_PROBES )
	uniform vec3 lightProbe[ 9 ];
#endif
vec3 shGetIrradianceAt( in vec3 normal, in vec3 shCoefficients[ 9 ] ) {
	float x = normal.x, y = normal.y, z = normal.z;
	vec3 result = shCoefficients[ 0 ] * 0.886227;
	result += shCoefficients[ 1 ] * 2.0 * 0.511664 * y;
	result += shCoefficients[ 2 ] * 2.0 * 0.511664 * z;
	result += shCoefficients[ 3 ] * 2.0 * 0.511664 * x;
	result += shCoefficients[ 4 ] * 2.0 * 0.429043 * x * y;
	result += shCoefficients[ 5 ] * 2.0 * 0.429043 * y * z;
	result += shCoefficients[ 6 ] * ( 0.743125 * z * z - 0.247708 );
	result += shCoefficients[ 7 ] * 2.0 * 0.429043 * x * z;
	result += shCoefficients[ 8 ] * 0.429043 * ( x * x - y * y );
	return result;
}
vec3 getLightProbeIrradiance( const in vec3 lightProbe[ 9 ], const in vec3 normal ) {
	vec3 worldNormal = inverseTransformDirection( normal, viewMatrix );
	vec3 irradiance = shGetIrradianceAt( worldNormal, lightProbe );
	return irradiance;
}
vec3 getAmbientLightIrradiance( const in vec3 ambientLightColor ) {
	vec3 irradiance = ambientLightColor;
	return irradiance;
}
float getDistanceAttenuation( const in float lightDistance, const in float cutoffDistance, const in float decayExponent ) {
	float distanceFalloff = 1.0 / max( pow( lightDistance, decayExponent ), 0.01 );
	if ( cutoffDistance > 0.0 ) {
		distanceFalloff *= pow2( saturate( 1.0 - pow4( lightDistance / cutoffDistance ) ) );
	}
	return distanceFalloff;
}
float getSpotAttenuation( const in float coneCosine, const in float penumbraCosine, const in float angleCosine ) {
	return smoothstep( coneCosine, penumbraCosine, angleCosine );
}
#if NUM_DIR_LIGHTS > 0
	struct DirectionalLight {
		vec3 direction;
		vec3 color;
	};
	uniform DirectionalLight directionalLights[ NUM_DIR_LIGHTS ];
	void getDirectionalLightInfo( const in DirectionalLight directionalLight, out IncidentLight light ) {
		light.color = directionalLight.color;
		light.direction = directionalLight.direction;
		light.visible = true;
	}
#endif
#if NUM_POINT_LIGHTS > 0
	struct PointLight {
		vec3 position;
		vec3 color;
		float distance;
		float decay;
	};
	uniform PointLight pointLights[ NUM_POINT_LIGHTS ];
	void getPointLightInfo( const in PointLight pointLight, const in vec3 geometryPosition, out IncidentLight light ) {
		vec3 lVector = pointLight.position - geometryPosition;
		light.direction = normalize( lVector );
		float lightDistance = length( lVector );
		light.color = pointLight.color;
		light.color *= getDistanceAttenuation( lightDistance, pointLight.distance, pointLight.decay );
		light.visible = ( light.color != vec3( 0.0 ) );
	}
#endif
#if NUM_SPOT_LIGHTS > 0
	struct SpotLight {
		vec3 position;
		vec3 direction;
		vec3 color;
		float distance;
		float decay;
		float coneCos;
		float penumbraCos;
	};
	uniform SpotLight spotLights[ NUM_SPOT_LIGHTS ];
	void getSpotLightInfo( const in SpotLight spotLight, const in vec3 geometryPosition, out IncidentLight light ) {
		vec3 lVector = spotLight.position - geometryPosition;
		light.direction = normalize( lVector );
		float angleCos = dot( light.direction, spotLight.direction );
		float spotAttenuation = getSpotAttenuation( spotLight.coneCos, spotLight.penumbraCos, angleCos );
		if ( spotAttenuation > 0.0 ) {
			float lightDistance = length( lVector );
			light.color = spotLight.color * spotAttenuation;
			light.color *= getDistanceAttenuation( lightDistance, spotLight.distance, spotLight.decay );
			light.visible = ( light.color != vec3( 0.0 ) );
		} else {
			light.color = vec3( 0.0 );
			light.visible = false;
		}
	}
#endif
#if NUM_RECT_AREA_LIGHTS > 0
	struct RectAreaLight {
		vec3 color;
		vec3 position;
		vec3 halfWidth;
		vec3 halfHeight;
	};
	uniform sampler2D ltc_1;	uniform sampler2D ltc_2;
	uniform RectAreaLight rectAreaLights[ NUM_RECT_AREA_LIGHTS ];
#endif
#if NUM_HEMI_LIGHTS > 0
	struct HemisphereLight {
		vec3 direction;
		vec3 skyColor;
		vec3 groundColor;
	};
	uniform HemisphereLight hemisphereLights[ NUM_HEMI_LIGHTS ];
	vec3 getHemisphereLightIrradiance( const in HemisphereLight hemiLight, const in vec3 normal ) {
		float dotNL = dot( normal, hemiLight.direction );
		float hemiDiffuseWeight = 0.5 * dotNL + 0.5;
		vec3 irradiance = mix( hemiLight.groundColor, hemiLight.skyColor, hemiDiffuseWeight );
		return irradiance;
	}
#endif`,Yb=`#ifdef USE_ENVMAP
	vec3 getIBLIrradiance( const in vec3 normal ) {
		#ifdef ENVMAP_TYPE_CUBE_UV
			vec3 worldNormal = inverseTransformDirection( normal, viewMatrix );
			vec4 envMapColor = textureCubeUV( envMap, envMapRotation * worldNormal, 1.0 );
			return PI * envMapColor.rgb * envMapIntensity;
		#else
			return vec3( 0.0 );
		#endif
	}
	vec3 getIBLRadiance( const in vec3 viewDir, const in vec3 normal, const in float roughness ) {
		#ifdef ENVMAP_TYPE_CUBE_UV
			vec3 reflectVec = reflect( - viewDir, normal );
			reflectVec = normalize( mix( reflectVec, normal, roughness * roughness) );
			reflectVec = inverseTransformDirection( reflectVec, viewMatrix );
			vec4 envMapColor = textureCubeUV( envMap, envMapRotation * reflectVec, roughness );
			return envMapColor.rgb * envMapIntensity;
		#else
			return vec3( 0.0 );
		#endif
	}
	#ifdef USE_ANISOTROPY
		vec3 getIBLAnisotropyRadiance( const in vec3 viewDir, const in vec3 normal, const in float roughness, const in vec3 bitangent, const in float anisotropy ) {
			#ifdef ENVMAP_TYPE_CUBE_UV
				vec3 bentNormal = cross( bitangent, viewDir );
				bentNormal = normalize( cross( bentNormal, bitangent ) );
				bentNormal = normalize( mix( bentNormal, normal, pow2( pow2( 1.0 - anisotropy * ( 1.0 - roughness ) ) ) ) );
				return getIBLRadiance( viewDir, bentNormal, roughness );
			#else
				return vec3( 0.0 );
			#endif
		}
	#endif
#endif`,jb=`ToonMaterial material;
material.diffuseColor = diffuseColor.rgb;`,Zb=`varying vec3 vViewPosition;
struct ToonMaterial {
	vec3 diffuseColor;
};
void RE_Direct_Toon( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in ToonMaterial material, inout ReflectedLight reflectedLight ) {
	vec3 irradiance = getGradientIrradiance( geometryNormal, directLight.direction ) * directLight.color;
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectDiffuse_Toon( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in ToonMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
#define RE_Direct				RE_Direct_Toon
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Toon`,Jb=`BlinnPhongMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularColor = specular;
material.specularShininess = shininess;
material.specularStrength = specularStrength;`,Kb=`varying vec3 vViewPosition;
struct BlinnPhongMaterial {
	vec3 diffuseColor;
	vec3 specularColor;
	float specularShininess;
	float specularStrength;
};
void RE_Direct_BlinnPhong( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in BlinnPhongMaterial material, inout ReflectedLight reflectedLight ) {
	float dotNL = saturate( dot( geometryNormal, directLight.direction ) );
	vec3 irradiance = dotNL * directLight.color;
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
	reflectedLight.directSpecular += irradiance * BRDF_BlinnPhong( directLight.direction, geometryViewDir, geometryNormal, material.specularColor, material.specularShininess ) * material.specularStrength;
}
void RE_IndirectDiffuse_BlinnPhong( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in BlinnPhongMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
#define RE_Direct				RE_Direct_BlinnPhong
#define RE_IndirectDiffuse		RE_IndirectDiffuse_BlinnPhong`,Qb=`PhysicalMaterial material;
material.diffuseColor = diffuseColor.rgb * ( 1.0 - metalnessFactor );
vec3 dxy = max( abs( dFdx( nonPerturbedNormal ) ), abs( dFdy( nonPerturbedNormal ) ) );
float geometryRoughness = max( max( dxy.x, dxy.y ), dxy.z );
material.roughness = max( roughnessFactor, 0.0525 );material.roughness += geometryRoughness;
material.roughness = min( material.roughness, 1.0 );
#ifdef IOR
	material.ior = ior;
	#ifdef USE_SPECULAR
		float specularIntensityFactor = specularIntensity;
		vec3 specularColorFactor = specularColor;
		#ifdef USE_SPECULAR_COLORMAP
			specularColorFactor *= texture2D( specularColorMap, vSpecularColorMapUv ).rgb;
		#endif
		#ifdef USE_SPECULAR_INTENSITYMAP
			specularIntensityFactor *= texture2D( specularIntensityMap, vSpecularIntensityMapUv ).a;
		#endif
		material.specularF90 = mix( specularIntensityFactor, 1.0, metalnessFactor );
	#else
		float specularIntensityFactor = 1.0;
		vec3 specularColorFactor = vec3( 1.0 );
		material.specularF90 = 1.0;
	#endif
	material.specularColor = mix( min( pow2( ( material.ior - 1.0 ) / ( material.ior + 1.0 ) ) * specularColorFactor, vec3( 1.0 ) ) * specularIntensityFactor, diffuseColor.rgb, metalnessFactor );
#else
	material.specularColor = mix( vec3( 0.04 ), diffuseColor.rgb, metalnessFactor );
	material.specularF90 = 1.0;
#endif
#ifdef USE_CLEARCOAT
	material.clearcoat = clearcoat;
	material.clearcoatRoughness = clearcoatRoughness;
	material.clearcoatF0 = vec3( 0.04 );
	material.clearcoatF90 = 1.0;
	#ifdef USE_CLEARCOATMAP
		material.clearcoat *= texture2D( clearcoatMap, vClearcoatMapUv ).x;
	#endif
	#ifdef USE_CLEARCOAT_ROUGHNESSMAP
		material.clearcoatRoughness *= texture2D( clearcoatRoughnessMap, vClearcoatRoughnessMapUv ).y;
	#endif
	material.clearcoat = saturate( material.clearcoat );	material.clearcoatRoughness = max( material.clearcoatRoughness, 0.0525 );
	material.clearcoatRoughness += geometryRoughness;
	material.clearcoatRoughness = min( material.clearcoatRoughness, 1.0 );
#endif
#ifdef USE_DISPERSION
	material.dispersion = dispersion;
#endif
#ifdef USE_IRIDESCENCE
	material.iridescence = iridescence;
	material.iridescenceIOR = iridescenceIOR;
	#ifdef USE_IRIDESCENCEMAP
		material.iridescence *= texture2D( iridescenceMap, vIridescenceMapUv ).r;
	#endif
	#ifdef USE_IRIDESCENCE_THICKNESSMAP
		material.iridescenceThickness = (iridescenceThicknessMaximum - iridescenceThicknessMinimum) * texture2D( iridescenceThicknessMap, vIridescenceThicknessMapUv ).g + iridescenceThicknessMinimum;
	#else
		material.iridescenceThickness = iridescenceThicknessMaximum;
	#endif
#endif
#ifdef USE_SHEEN
	material.sheenColor = sheenColor;
	#ifdef USE_SHEEN_COLORMAP
		material.sheenColor *= texture2D( sheenColorMap, vSheenColorMapUv ).rgb;
	#endif
	material.sheenRoughness = clamp( sheenRoughness, 0.07, 1.0 );
	#ifdef USE_SHEEN_ROUGHNESSMAP
		material.sheenRoughness *= texture2D( sheenRoughnessMap, vSheenRoughnessMapUv ).a;
	#endif
#endif
#ifdef USE_ANISOTROPY
	#ifdef USE_ANISOTROPYMAP
		mat2 anisotropyMat = mat2( anisotropyVector.x, anisotropyVector.y, - anisotropyVector.y, anisotropyVector.x );
		vec3 anisotropyPolar = texture2D( anisotropyMap, vAnisotropyMapUv ).rgb;
		vec2 anisotropyV = anisotropyMat * normalize( 2.0 * anisotropyPolar.rg - vec2( 1.0 ) ) * anisotropyPolar.b;
	#else
		vec2 anisotropyV = anisotropyVector;
	#endif
	material.anisotropy = length( anisotropyV );
	if( material.anisotropy == 0.0 ) {
		anisotropyV = vec2( 1.0, 0.0 );
	} else {
		anisotropyV /= material.anisotropy;
		material.anisotropy = saturate( material.anisotropy );
	}
	material.alphaT = mix( pow2( material.roughness ), 1.0, pow2( material.anisotropy ) );
	material.anisotropyT = tbn[ 0 ] * anisotropyV.x + tbn[ 1 ] * anisotropyV.y;
	material.anisotropyB = tbn[ 1 ] * anisotropyV.x - tbn[ 0 ] * anisotropyV.y;
#endif`,tS=`struct PhysicalMaterial {
	vec3 diffuseColor;
	float roughness;
	vec3 specularColor;
	float specularF90;
	float dispersion;
	#ifdef USE_CLEARCOAT
		float clearcoat;
		float clearcoatRoughness;
		vec3 clearcoatF0;
		float clearcoatF90;
	#endif
	#ifdef USE_IRIDESCENCE
		float iridescence;
		float iridescenceIOR;
		float iridescenceThickness;
		vec3 iridescenceFresnel;
		vec3 iridescenceF0;
	#endif
	#ifdef USE_SHEEN
		vec3 sheenColor;
		float sheenRoughness;
	#endif
	#ifdef IOR
		float ior;
	#endif
	#ifdef USE_TRANSMISSION
		float transmission;
		float transmissionAlpha;
		float thickness;
		float attenuationDistance;
		vec3 attenuationColor;
	#endif
	#ifdef USE_ANISOTROPY
		float anisotropy;
		float alphaT;
		vec3 anisotropyT;
		vec3 anisotropyB;
	#endif
};
vec3 clearcoatSpecularDirect = vec3( 0.0 );
vec3 clearcoatSpecularIndirect = vec3( 0.0 );
vec3 sheenSpecularDirect = vec3( 0.0 );
vec3 sheenSpecularIndirect = vec3(0.0 );
vec3 Schlick_to_F0( const in vec3 f, const in float f90, const in float dotVH ) {
    float x = clamp( 1.0 - dotVH, 0.0, 1.0 );
    float x2 = x * x;
    float x5 = clamp( x * x2 * x2, 0.0, 0.9999 );
    return ( f - vec3( f90 ) * x5 ) / ( 1.0 - x5 );
}
float V_GGX_SmithCorrelated( const in float alpha, const in float dotNL, const in float dotNV ) {
	float a2 = pow2( alpha );
	float gv = dotNL * sqrt( a2 + ( 1.0 - a2 ) * pow2( dotNV ) );
	float gl = dotNV * sqrt( a2 + ( 1.0 - a2 ) * pow2( dotNL ) );
	return 0.5 / max( gv + gl, EPSILON );
}
float D_GGX( const in float alpha, const in float dotNH ) {
	float a2 = pow2( alpha );
	float denom = pow2( dotNH ) * ( a2 - 1.0 ) + 1.0;
	return RECIPROCAL_PI * a2 / pow2( denom );
}
#ifdef USE_ANISOTROPY
	float V_GGX_SmithCorrelated_Anisotropic( const in float alphaT, const in float alphaB, const in float dotTV, const in float dotBV, const in float dotTL, const in float dotBL, const in float dotNV, const in float dotNL ) {
		float gv = dotNL * length( vec3( alphaT * dotTV, alphaB * dotBV, dotNV ) );
		float gl = dotNV * length( vec3( alphaT * dotTL, alphaB * dotBL, dotNL ) );
		float v = 0.5 / ( gv + gl );
		return saturate(v);
	}
	float D_GGX_Anisotropic( const in float alphaT, const in float alphaB, const in float dotNH, const in float dotTH, const in float dotBH ) {
		float a2 = alphaT * alphaB;
		highp vec3 v = vec3( alphaB * dotTH, alphaT * dotBH, a2 * dotNH );
		highp float v2 = dot( v, v );
		float w2 = a2 / v2;
		return RECIPROCAL_PI * a2 * pow2 ( w2 );
	}
#endif
#ifdef USE_CLEARCOAT
	vec3 BRDF_GGX_Clearcoat( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, const in PhysicalMaterial material) {
		vec3 f0 = material.clearcoatF0;
		float f90 = material.clearcoatF90;
		float roughness = material.clearcoatRoughness;
		float alpha = pow2( roughness );
		vec3 halfDir = normalize( lightDir + viewDir );
		float dotNL = saturate( dot( normal, lightDir ) );
		float dotNV = saturate( dot( normal, viewDir ) );
		float dotNH = saturate( dot( normal, halfDir ) );
		float dotVH = saturate( dot( viewDir, halfDir ) );
		vec3 F = F_Schlick( f0, f90, dotVH );
		float V = V_GGX_SmithCorrelated( alpha, dotNL, dotNV );
		float D = D_GGX( alpha, dotNH );
		return F * ( V * D );
	}
#endif
vec3 BRDF_GGX( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, const in PhysicalMaterial material ) {
	vec3 f0 = material.specularColor;
	float f90 = material.specularF90;
	float roughness = material.roughness;
	float alpha = pow2( roughness );
	vec3 halfDir = normalize( lightDir + viewDir );
	float dotNL = saturate( dot( normal, lightDir ) );
	float dotNV = saturate( dot( normal, viewDir ) );
	float dotNH = saturate( dot( normal, halfDir ) );
	float dotVH = saturate( dot( viewDir, halfDir ) );
	vec3 F = F_Schlick( f0, f90, dotVH );
	#ifdef USE_IRIDESCENCE
		F = mix( F, material.iridescenceFresnel, material.iridescence );
	#endif
	#ifdef USE_ANISOTROPY
		float dotTL = dot( material.anisotropyT, lightDir );
		float dotTV = dot( material.anisotropyT, viewDir );
		float dotTH = dot( material.anisotropyT, halfDir );
		float dotBL = dot( material.anisotropyB, lightDir );
		float dotBV = dot( material.anisotropyB, viewDir );
		float dotBH = dot( material.anisotropyB, halfDir );
		float V = V_GGX_SmithCorrelated_Anisotropic( material.alphaT, alpha, dotTV, dotBV, dotTL, dotBL, dotNV, dotNL );
		float D = D_GGX_Anisotropic( material.alphaT, alpha, dotNH, dotTH, dotBH );
	#else
		float V = V_GGX_SmithCorrelated( alpha, dotNL, dotNV );
		float D = D_GGX( alpha, dotNH );
	#endif
	return F * ( V * D );
}
vec2 LTC_Uv( const in vec3 N, const in vec3 V, const in float roughness ) {
	const float LUT_SIZE = 64.0;
	const float LUT_SCALE = ( LUT_SIZE - 1.0 ) / LUT_SIZE;
	const float LUT_BIAS = 0.5 / LUT_SIZE;
	float dotNV = saturate( dot( N, V ) );
	vec2 uv = vec2( roughness, sqrt( 1.0 - dotNV ) );
	uv = uv * LUT_SCALE + LUT_BIAS;
	return uv;
}
float LTC_ClippedSphereFormFactor( const in vec3 f ) {
	float l = length( f );
	return max( ( l * l + f.z ) / ( l + 1.0 ), 0.0 );
}
vec3 LTC_EdgeVectorFormFactor( const in vec3 v1, const in vec3 v2 ) {
	float x = dot( v1, v2 );
	float y = abs( x );
	float a = 0.8543985 + ( 0.4965155 + 0.0145206 * y ) * y;
	float b = 3.4175940 + ( 4.1616724 + y ) * y;
	float v = a / b;
	float theta_sintheta = ( x > 0.0 ) ? v : 0.5 * inversesqrt( max( 1.0 - x * x, 1e-7 ) ) - v;
	return cross( v1, v2 ) * theta_sintheta;
}
vec3 LTC_Evaluate( const in vec3 N, const in vec3 V, const in vec3 P, const in mat3 mInv, const in vec3 rectCoords[ 4 ] ) {
	vec3 v1 = rectCoords[ 1 ] - rectCoords[ 0 ];
	vec3 v2 = rectCoords[ 3 ] - rectCoords[ 0 ];
	vec3 lightNormal = cross( v1, v2 );
	if( dot( lightNormal, P - rectCoords[ 0 ] ) < 0.0 ) return vec3( 0.0 );
	vec3 T1, T2;
	T1 = normalize( V - N * dot( V, N ) );
	T2 = - cross( N, T1 );
	mat3 mat = mInv * transposeMat3( mat3( T1, T2, N ) );
	vec3 coords[ 4 ];
	coords[ 0 ] = mat * ( rectCoords[ 0 ] - P );
	coords[ 1 ] = mat * ( rectCoords[ 1 ] - P );
	coords[ 2 ] = mat * ( rectCoords[ 2 ] - P );
	coords[ 3 ] = mat * ( rectCoords[ 3 ] - P );
	coords[ 0 ] = normalize( coords[ 0 ] );
	coords[ 1 ] = normalize( coords[ 1 ] );
	coords[ 2 ] = normalize( coords[ 2 ] );
	coords[ 3 ] = normalize( coords[ 3 ] );
	vec3 vectorFormFactor = vec3( 0.0 );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 0 ], coords[ 1 ] );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 1 ], coords[ 2 ] );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 2 ], coords[ 3 ] );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 3 ], coords[ 0 ] );
	float result = LTC_ClippedSphereFormFactor( vectorFormFactor );
	return vec3( result );
}
#if defined( USE_SHEEN )
float D_Charlie( float roughness, float dotNH ) {
	float alpha = pow2( roughness );
	float invAlpha = 1.0 / alpha;
	float cos2h = dotNH * dotNH;
	float sin2h = max( 1.0 - cos2h, 0.0078125 );
	return ( 2.0 + invAlpha ) * pow( sin2h, invAlpha * 0.5 ) / ( 2.0 * PI );
}
float V_Neubelt( float dotNV, float dotNL ) {
	return saturate( 1.0 / ( 4.0 * ( dotNL + dotNV - dotNL * dotNV ) ) );
}
vec3 BRDF_Sheen( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, vec3 sheenColor, const in float sheenRoughness ) {
	vec3 halfDir = normalize( lightDir + viewDir );
	float dotNL = saturate( dot( normal, lightDir ) );
	float dotNV = saturate( dot( normal, viewDir ) );
	float dotNH = saturate( dot( normal, halfDir ) );
	float D = D_Charlie( sheenRoughness, dotNH );
	float V = V_Neubelt( dotNV, dotNL );
	return sheenColor * ( D * V );
}
#endif
float IBLSheenBRDF( const in vec3 normal, const in vec3 viewDir, const in float roughness ) {
	float dotNV = saturate( dot( normal, viewDir ) );
	float r2 = roughness * roughness;
	float a = roughness < 0.25 ? -339.2 * r2 + 161.4 * roughness - 25.9 : -8.48 * r2 + 14.3 * roughness - 9.95;
	float b = roughness < 0.25 ? 44.0 * r2 - 23.7 * roughness + 3.26 : 1.97 * r2 - 3.27 * roughness + 0.72;
	float DG = exp( a * dotNV + b ) + ( roughness < 0.25 ? 0.0 : 0.1 * ( roughness - 0.25 ) );
	return saturate( DG * RECIPROCAL_PI );
}
vec2 DFGApprox( const in vec3 normal, const in vec3 viewDir, const in float roughness ) {
	float dotNV = saturate( dot( normal, viewDir ) );
	const vec4 c0 = vec4( - 1, - 0.0275, - 0.572, 0.022 );
	const vec4 c1 = vec4( 1, 0.0425, 1.04, - 0.04 );
	vec4 r = roughness * c0 + c1;
	float a004 = min( r.x * r.x, exp2( - 9.28 * dotNV ) ) * r.x + r.y;
	vec2 fab = vec2( - 1.04, 1.04 ) * a004 + r.zw;
	return fab;
}
vec3 EnvironmentBRDF( const in vec3 normal, const in vec3 viewDir, const in vec3 specularColor, const in float specularF90, const in float roughness ) {
	vec2 fab = DFGApprox( normal, viewDir, roughness );
	return specularColor * fab.x + specularF90 * fab.y;
}
#ifdef USE_IRIDESCENCE
void computeMultiscatteringIridescence( const in vec3 normal, const in vec3 viewDir, const in vec3 specularColor, const in float specularF90, const in float iridescence, const in vec3 iridescenceF0, const in float roughness, inout vec3 singleScatter, inout vec3 multiScatter ) {
#else
void computeMultiscattering( const in vec3 normal, const in vec3 viewDir, const in vec3 specularColor, const in float specularF90, const in float roughness, inout vec3 singleScatter, inout vec3 multiScatter ) {
#endif
	vec2 fab = DFGApprox( normal, viewDir, roughness );
	#ifdef USE_IRIDESCENCE
		vec3 Fr = mix( specularColor, iridescenceF0, iridescence );
	#else
		vec3 Fr = specularColor;
	#endif
	vec3 FssEss = Fr * fab.x + specularF90 * fab.y;
	float Ess = fab.x + fab.y;
	float Ems = 1.0 - Ess;
	vec3 Favg = Fr + ( 1.0 - Fr ) * 0.047619;	vec3 Fms = FssEss * Favg / ( 1.0 - Ems * Favg );
	singleScatter += FssEss;
	multiScatter += Fms * Ems;
}
#if NUM_RECT_AREA_LIGHTS > 0
	void RE_Direct_RectArea_Physical( const in RectAreaLight rectAreaLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight ) {
		vec3 normal = geometryNormal;
		vec3 viewDir = geometryViewDir;
		vec3 position = geometryPosition;
		vec3 lightPos = rectAreaLight.position;
		vec3 halfWidth = rectAreaLight.halfWidth;
		vec3 halfHeight = rectAreaLight.halfHeight;
		vec3 lightColor = rectAreaLight.color;
		float roughness = material.roughness;
		vec3 rectCoords[ 4 ];
		rectCoords[ 0 ] = lightPos + halfWidth - halfHeight;		rectCoords[ 1 ] = lightPos - halfWidth - halfHeight;
		rectCoords[ 2 ] = lightPos - halfWidth + halfHeight;
		rectCoords[ 3 ] = lightPos + halfWidth + halfHeight;
		vec2 uv = LTC_Uv( normal, viewDir, roughness );
		vec4 t1 = texture2D( ltc_1, uv );
		vec4 t2 = texture2D( ltc_2, uv );
		mat3 mInv = mat3(
			vec3( t1.x, 0, t1.y ),
			vec3(    0, 1,    0 ),
			vec3( t1.z, 0, t1.w )
		);
		vec3 fresnel = ( material.specularColor * t2.x + ( vec3( 1.0 ) - material.specularColor ) * t2.y );
		reflectedLight.directSpecular += lightColor * fresnel * LTC_Evaluate( normal, viewDir, position, mInv, rectCoords );
		reflectedLight.directDiffuse += lightColor * material.diffuseColor * LTC_Evaluate( normal, viewDir, position, mat3( 1.0 ), rectCoords );
	}
#endif
void RE_Direct_Physical( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight ) {
	float dotNL = saturate( dot( geometryNormal, directLight.direction ) );
	vec3 irradiance = dotNL * directLight.color;
	#ifdef USE_CLEARCOAT
		float dotNLcc = saturate( dot( geometryClearcoatNormal, directLight.direction ) );
		vec3 ccIrradiance = dotNLcc * directLight.color;
		clearcoatSpecularDirect += ccIrradiance * BRDF_GGX_Clearcoat( directLight.direction, geometryViewDir, geometryClearcoatNormal, material );
	#endif
	#ifdef USE_SHEEN
		sheenSpecularDirect += irradiance * BRDF_Sheen( directLight.direction, geometryViewDir, geometryNormal, material.sheenColor, material.sheenRoughness );
	#endif
	reflectedLight.directSpecular += irradiance * BRDF_GGX( directLight.direction, geometryViewDir, geometryNormal, material );
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectDiffuse_Physical( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectSpecular_Physical( const in vec3 radiance, const in vec3 irradiance, const in vec3 clearcoatRadiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight) {
	#ifdef USE_CLEARCOAT
		clearcoatSpecularIndirect += clearcoatRadiance * EnvironmentBRDF( geometryClearcoatNormal, geometryViewDir, material.clearcoatF0, material.clearcoatF90, material.clearcoatRoughness );
	#endif
	#ifdef USE_SHEEN
		sheenSpecularIndirect += irradiance * material.sheenColor * IBLSheenBRDF( geometryNormal, geometryViewDir, material.sheenRoughness );
	#endif
	vec3 singleScattering = vec3( 0.0 );
	vec3 multiScattering = vec3( 0.0 );
	vec3 cosineWeightedIrradiance = irradiance * RECIPROCAL_PI;
	#ifdef USE_IRIDESCENCE
		computeMultiscatteringIridescence( geometryNormal, geometryViewDir, material.specularColor, material.specularF90, material.iridescence, material.iridescenceFresnel, material.roughness, singleScattering, multiScattering );
	#else
		computeMultiscattering( geometryNormal, geometryViewDir, material.specularColor, material.specularF90, material.roughness, singleScattering, multiScattering );
	#endif
	vec3 totalScattering = singleScattering + multiScattering;
	vec3 diffuse = material.diffuseColor * ( 1.0 - max( max( totalScattering.r, totalScattering.g ), totalScattering.b ) );
	reflectedLight.indirectSpecular += radiance * singleScattering;
	reflectedLight.indirectSpecular += multiScattering * cosineWeightedIrradiance;
	reflectedLight.indirectDiffuse += diffuse * cosineWeightedIrradiance;
}
#define RE_Direct				RE_Direct_Physical
#define RE_Direct_RectArea		RE_Direct_RectArea_Physical
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Physical
#define RE_IndirectSpecular		RE_IndirectSpecular_Physical
float computeSpecularOcclusion( const in float dotNV, const in float ambientOcclusion, const in float roughness ) {
	return saturate( pow( dotNV + ambientOcclusion, exp2( - 16.0 * roughness - 1.0 ) ) - 1.0 + ambientOcclusion );
}`,eS=`
vec3 geometryPosition = - vViewPosition;
vec3 geometryNormal = normal;
vec3 geometryViewDir = ( isOrthographic ) ? vec3( 0, 0, 1 ) : normalize( vViewPosition );
vec3 geometryClearcoatNormal = vec3( 0.0 );
#ifdef USE_CLEARCOAT
	geometryClearcoatNormal = clearcoatNormal;
#endif
#ifdef USE_IRIDESCENCE
	float dotNVi = saturate( dot( normal, geometryViewDir ) );
	if ( material.iridescenceThickness == 0.0 ) {
		material.iridescence = 0.0;
	} else {
		material.iridescence = saturate( material.iridescence );
	}
	if ( material.iridescence > 0.0 ) {
		material.iridescenceFresnel = evalIridescence( 1.0, material.iridescenceIOR, dotNVi, material.iridescenceThickness, material.specularColor );
		material.iridescenceF0 = Schlick_to_F0( material.iridescenceFresnel, 1.0, dotNVi );
	}
#endif
IncidentLight directLight;
#if ( NUM_POINT_LIGHTS > 0 ) && defined( RE_Direct )
	PointLight pointLight;
	#if defined( USE_SHADOWMAP ) && NUM_POINT_LIGHT_SHADOWS > 0
	PointLightShadow pointLightShadow;
	#endif
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_POINT_LIGHTS; i ++ ) {
		pointLight = pointLights[ i ];
		getPointLightInfo( pointLight, geometryPosition, directLight );
		#if defined( USE_SHADOWMAP ) && ( UNROLLED_LOOP_INDEX < NUM_POINT_LIGHT_SHADOWS )
		pointLightShadow = pointLightShadows[ i ];
		directLight.color *= ( directLight.visible && receiveShadow ) ? getPointShadow( pointShadowMap[ i ], pointLightShadow.shadowMapSize, pointLightShadow.shadowIntensity, pointLightShadow.shadowBias, pointLightShadow.shadowRadius, vPointShadowCoord[ i ], pointLightShadow.shadowCameraNear, pointLightShadow.shadowCameraFar ) : 1.0;
		#endif
		RE_Direct( directLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if ( NUM_SPOT_LIGHTS > 0 ) && defined( RE_Direct )
	SpotLight spotLight;
	vec4 spotColor;
	vec3 spotLightCoord;
	bool inSpotLightMap;
	#if defined( USE_SHADOWMAP ) && NUM_SPOT_LIGHT_SHADOWS > 0
	SpotLightShadow spotLightShadow;
	#endif
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_SPOT_LIGHTS; i ++ ) {
		spotLight = spotLights[ i ];
		getSpotLightInfo( spotLight, geometryPosition, directLight );
		#if ( UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS )
		#define SPOT_LIGHT_MAP_INDEX UNROLLED_LOOP_INDEX
		#elif ( UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS )
		#define SPOT_LIGHT_MAP_INDEX NUM_SPOT_LIGHT_MAPS
		#else
		#define SPOT_LIGHT_MAP_INDEX ( UNROLLED_LOOP_INDEX - NUM_SPOT_LIGHT_SHADOWS + NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS )
		#endif
		#if ( SPOT_LIGHT_MAP_INDEX < NUM_SPOT_LIGHT_MAPS )
			spotLightCoord = vSpotLightCoord[ i ].xyz / vSpotLightCoord[ i ].w;
			inSpotLightMap = all( lessThan( abs( spotLightCoord * 2. - 1. ), vec3( 1.0 ) ) );
			spotColor = texture2D( spotLightMap[ SPOT_LIGHT_MAP_INDEX ], spotLightCoord.xy );
			directLight.color = inSpotLightMap ? directLight.color * spotColor.rgb : directLight.color;
		#endif
		#undef SPOT_LIGHT_MAP_INDEX
		#if defined( USE_SHADOWMAP ) && ( UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS )
		spotLightShadow = spotLightShadows[ i ];
		directLight.color *= ( directLight.visible && receiveShadow ) ? getShadow( spotShadowMap[ i ], spotLightShadow.shadowMapSize, spotLightShadow.shadowIntensity, spotLightShadow.shadowBias, spotLightShadow.shadowRadius, vSpotLightCoord[ i ] ) : 1.0;
		#endif
		RE_Direct( directLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if ( NUM_DIR_LIGHTS > 0 ) && defined( RE_Direct )
	DirectionalLight directionalLight;
	#if defined( USE_SHADOWMAP ) && NUM_DIR_LIGHT_SHADOWS > 0
	DirectionalLightShadow directionalLightShadow;
	#endif
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_DIR_LIGHTS; i ++ ) {
		directionalLight = directionalLights[ i ];
		getDirectionalLightInfo( directionalLight, directLight );
		#if defined( USE_SHADOWMAP ) && ( UNROLLED_LOOP_INDEX < NUM_DIR_LIGHT_SHADOWS )
		directionalLightShadow = directionalLightShadows[ i ];
		directLight.color *= ( directLight.visible && receiveShadow ) ? getShadow( directionalShadowMap[ i ], directionalLightShadow.shadowMapSize, directionalLightShadow.shadowIntensity, directionalLightShadow.shadowBias, directionalLightShadow.shadowRadius, vDirectionalShadowCoord[ i ] ) : 1.0;
		#endif
		RE_Direct( directLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if ( NUM_RECT_AREA_LIGHTS > 0 ) && defined( RE_Direct_RectArea )
	RectAreaLight rectAreaLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_RECT_AREA_LIGHTS; i ++ ) {
		rectAreaLight = rectAreaLights[ i ];
		RE_Direct_RectArea( rectAreaLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if defined( RE_IndirectDiffuse )
	vec3 iblIrradiance = vec3( 0.0 );
	vec3 irradiance = getAmbientLightIrradiance( ambientLightColor );
	#if defined( USE_LIGHT_PROBES )
		irradiance += getLightProbeIrradiance( lightProbe, geometryNormal );
	#endif
	#if ( NUM_HEMI_LIGHTS > 0 )
		#pragma unroll_loop_start
		for ( int i = 0; i < NUM_HEMI_LIGHTS; i ++ ) {
			irradiance += getHemisphereLightIrradiance( hemisphereLights[ i ], geometryNormal );
		}
		#pragma unroll_loop_end
	#endif
#endif
#if defined( RE_IndirectSpecular )
	vec3 radiance = vec3( 0.0 );
	vec3 clearcoatRadiance = vec3( 0.0 );
#endif`,nS=`#if defined( RE_IndirectDiffuse )
	#ifdef USE_LIGHTMAP
		vec4 lightMapTexel = texture2D( lightMap, vLightMapUv );
		vec3 lightMapIrradiance = lightMapTexel.rgb * lightMapIntensity;
		irradiance += lightMapIrradiance;
	#endif
	#if defined( USE_ENVMAP ) && defined( STANDARD ) && defined( ENVMAP_TYPE_CUBE_UV )
		iblIrradiance += getIBLIrradiance( geometryNormal );
	#endif
#endif
#if defined( USE_ENVMAP ) && defined( RE_IndirectSpecular )
	#ifdef USE_ANISOTROPY
		radiance += getIBLAnisotropyRadiance( geometryViewDir, geometryNormal, material.roughness, material.anisotropyB, material.anisotropy );
	#else
		radiance += getIBLRadiance( geometryViewDir, geometryNormal, material.roughness );
	#endif
	#ifdef USE_CLEARCOAT
		clearcoatRadiance += getIBLRadiance( geometryViewDir, geometryClearcoatNormal, material.clearcoatRoughness );
	#endif
#endif`,iS=`#if defined( RE_IndirectDiffuse )
	RE_IndirectDiffuse( irradiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif
#if defined( RE_IndirectSpecular )
	RE_IndirectSpecular( radiance, iblIrradiance, clearcoatRadiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif`,rS=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	gl_FragDepth = vIsPerspective == 0.0 ? gl_FragCoord.z : log2( vFragDepth ) * logDepthBufFC * 0.5;
#endif`,sS=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	uniform float logDepthBufFC;
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,oS=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,aS=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	vFragDepth = 1.0 + gl_Position.w;
	vIsPerspective = float( isPerspectiveMatrix( projectionMatrix ) );
#endif`,cS=`#ifdef USE_MAP
	vec4 sampledDiffuseColor = texture2D( map, vMapUv );
	#ifdef DECODE_VIDEO_TEXTURE
		sampledDiffuseColor = sRGBTransferEOTF( sampledDiffuseColor );
	#endif
	diffuseColor *= sampledDiffuseColor;
#endif`,lS=`#ifdef USE_MAP
	uniform sampler2D map;
#endif`,hS=`#if defined( USE_MAP ) || defined( USE_ALPHAMAP )
	#if defined( USE_POINTS_UV )
		vec2 uv = vUv;
	#else
		vec2 uv = ( uvTransform * vec3( gl_PointCoord.x, 1.0 - gl_PointCoord.y, 1 ) ).xy;
	#endif
#endif
#ifdef USE_MAP
	diffuseColor *= texture2D( map, uv );
#endif
#ifdef USE_ALPHAMAP
	diffuseColor.a *= texture2D( alphaMap, uv ).g;
#endif`,uS=`#if defined( USE_POINTS_UV )
	varying vec2 vUv;
#else
	#if defined( USE_MAP ) || defined( USE_ALPHAMAP )
		uniform mat3 uvTransform;
	#endif
#endif
#ifdef USE_MAP
	uniform sampler2D map;
#endif
#ifdef USE_ALPHAMAP
	uniform sampler2D alphaMap;
#endif`,fS=`float metalnessFactor = metalness;
#ifdef USE_METALNESSMAP
	vec4 texelMetalness = texture2D( metalnessMap, vMetalnessMapUv );
	metalnessFactor *= texelMetalness.b;
#endif`,dS=`#ifdef USE_METALNESSMAP
	uniform sampler2D metalnessMap;
#endif`,pS=`#ifdef USE_INSTANCING_MORPH
	float morphTargetInfluences[ MORPHTARGETS_COUNT ];
	float morphTargetBaseInfluence = texelFetch( morphTexture, ivec2( 0, gl_InstanceID ), 0 ).r;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		morphTargetInfluences[i] =  texelFetch( morphTexture, ivec2( i + 1, gl_InstanceID ), 0 ).r;
	}
#endif`,mS=`#if defined( USE_MORPHCOLORS )
	vColor *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		#if defined( USE_COLOR_ALPHA )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ) * morphTargetInfluences[ i ];
		#elif defined( USE_COLOR )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ).rgb * morphTargetInfluences[ i ];
		#endif
	}
#endif`,gS=`#ifdef USE_MORPHNORMALS
	objectNormal *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) objectNormal += getMorph( gl_VertexID, i, 1 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,_S=`#ifdef USE_MORPHTARGETS
	#ifndef USE_INSTANCING_MORPH
		uniform float morphTargetBaseInfluence;
		uniform float morphTargetInfluences[ MORPHTARGETS_COUNT ];
	#endif
	uniform sampler2DArray morphTargetsTexture;
	uniform ivec2 morphTargetsTextureSize;
	vec4 getMorph( const in int vertexIndex, const in int morphTargetIndex, const in int offset ) {
		int texelIndex = vertexIndex * MORPHTARGETS_TEXTURE_STRIDE + offset;
		int y = texelIndex / morphTargetsTextureSize.x;
		int x = texelIndex - y * morphTargetsTextureSize.x;
		ivec3 morphUV = ivec3( x, y, morphTargetIndex );
		return texelFetch( morphTargetsTexture, morphUV, 0 );
	}
#endif`,vS=`#ifdef USE_MORPHTARGETS
	transformed *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) transformed += getMorph( gl_VertexID, i, 0 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,yS=`float faceDirection = gl_FrontFacing ? 1.0 : - 1.0;
#ifdef FLAT_SHADED
	vec3 fdx = dFdx( vViewPosition );
	vec3 fdy = dFdy( vViewPosition );
	vec3 normal = normalize( cross( fdx, fdy ) );
#else
	vec3 normal = normalize( vNormal );
	#ifdef DOUBLE_SIDED
		normal *= faceDirection;
	#endif
#endif
#if defined( USE_NORMALMAP_TANGENTSPACE ) || defined( USE_CLEARCOAT_NORMALMAP ) || defined( USE_ANISOTROPY )
	#ifdef USE_TANGENT
		mat3 tbn = mat3( normalize( vTangent ), normalize( vBitangent ), normal );
	#else
		mat3 tbn = getTangentFrame( - vViewPosition, normal,
		#if defined( USE_NORMALMAP )
			vNormalMapUv
		#elif defined( USE_CLEARCOAT_NORMALMAP )
			vClearcoatNormalMapUv
		#else
			vUv
		#endif
		);
	#endif
	#if defined( DOUBLE_SIDED ) && ! defined( FLAT_SHADED )
		tbn[0] *= faceDirection;
		tbn[1] *= faceDirection;
	#endif
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	#ifdef USE_TANGENT
		mat3 tbn2 = mat3( normalize( vTangent ), normalize( vBitangent ), normal );
	#else
		mat3 tbn2 = getTangentFrame( - vViewPosition, normal, vClearcoatNormalMapUv );
	#endif
	#if defined( DOUBLE_SIDED ) && ! defined( FLAT_SHADED )
		tbn2[0] *= faceDirection;
		tbn2[1] *= faceDirection;
	#endif
#endif
vec3 nonPerturbedNormal = normal;`,xS=`#ifdef USE_NORMALMAP_OBJECTSPACE
	normal = texture2D( normalMap, vNormalMapUv ).xyz * 2.0 - 1.0;
	#ifdef FLIP_SIDED
		normal = - normal;
	#endif
	#ifdef DOUBLE_SIDED
		normal = normal * faceDirection;
	#endif
	normal = normalize( normalMatrix * normal );
#elif defined( USE_NORMALMAP_TANGENTSPACE )
	vec3 mapN = texture2D( normalMap, vNormalMapUv ).xyz * 2.0 - 1.0;
	mapN.xy *= normalScale;
	normal = normalize( tbn * mapN );
#elif defined( USE_BUMPMAP )
	normal = perturbNormalArb( - vViewPosition, normal, dHdxy_fwd(), faceDirection );
#endif`,bS=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,SS=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,MS=`#ifndef FLAT_SHADED
	vNormal = normalize( transformedNormal );
	#ifdef USE_TANGENT
		vTangent = normalize( transformedTangent );
		vBitangent = normalize( cross( vNormal, vTangent ) * tangent.w );
	#endif
#endif`,wS=`#ifdef USE_NORMALMAP
	uniform sampler2D normalMap;
	uniform vec2 normalScale;
#endif
#ifdef USE_NORMALMAP_OBJECTSPACE
	uniform mat3 normalMatrix;
#endif
#if ! defined ( USE_TANGENT ) && ( defined ( USE_NORMALMAP_TANGENTSPACE ) || defined ( USE_CLEARCOAT_NORMALMAP ) || defined( USE_ANISOTROPY ) )
	mat3 getTangentFrame( vec3 eye_pos, vec3 surf_norm, vec2 uv ) {
		vec3 q0 = dFdx( eye_pos.xyz );
		vec3 q1 = dFdy( eye_pos.xyz );
		vec2 st0 = dFdx( uv.st );
		vec2 st1 = dFdy( uv.st );
		vec3 N = surf_norm;
		vec3 q1perp = cross( q1, N );
		vec3 q0perp = cross( N, q0 );
		vec3 T = q1perp * st0.x + q0perp * st1.x;
		vec3 B = q1perp * st0.y + q0perp * st1.y;
		float det = max( dot( T, T ), dot( B, B ) );
		float scale = ( det == 0.0 ) ? 0.0 : inversesqrt( det );
		return mat3( T * scale, B * scale, N );
	}
#endif`,ES=`#ifdef USE_CLEARCOAT
	vec3 clearcoatNormal = nonPerturbedNormal;
#endif`,TS=`#ifdef USE_CLEARCOAT_NORMALMAP
	vec3 clearcoatMapN = texture2D( clearcoatNormalMap, vClearcoatNormalMapUv ).xyz * 2.0 - 1.0;
	clearcoatMapN.xy *= clearcoatNormalScale;
	clearcoatNormal = normalize( tbn2 * clearcoatMapN );
#endif`,AS=`#ifdef USE_CLEARCOATMAP
	uniform sampler2D clearcoatMap;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	uniform sampler2D clearcoatNormalMap;
	uniform vec2 clearcoatNormalScale;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	uniform sampler2D clearcoatRoughnessMap;
#endif`,CS=`#ifdef USE_IRIDESCENCEMAP
	uniform sampler2D iridescenceMap;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	uniform sampler2D iridescenceThicknessMap;
#endif`,RS=`#ifdef OPAQUE
diffuseColor.a = 1.0;
#endif
#ifdef USE_TRANSMISSION
diffuseColor.a *= material.transmissionAlpha;
#endif
gl_FragColor = vec4( outgoingLight, diffuseColor.a );`,PS=`vec3 packNormalToRGB( const in vec3 normal ) {
	return normalize( normal ) * 0.5 + 0.5;
}
vec3 unpackRGBToNormal( const in vec3 rgb ) {
	return 2.0 * rgb.xyz - 1.0;
}
const float PackUpscale = 256. / 255.;const float UnpackDownscale = 255. / 256.;const float ShiftRight8 = 1. / 256.;
const float Inv255 = 1. / 255.;
const vec4 PackFactors = vec4( 1.0, 256.0, 256.0 * 256.0, 256.0 * 256.0 * 256.0 );
const vec2 UnpackFactors2 = vec2( UnpackDownscale, 1.0 / PackFactors.g );
const vec3 UnpackFactors3 = vec3( UnpackDownscale / PackFactors.rg, 1.0 / PackFactors.b );
const vec4 UnpackFactors4 = vec4( UnpackDownscale / PackFactors.rgb, 1.0 / PackFactors.a );
vec4 packDepthToRGBA( const in float v ) {
	if( v <= 0.0 )
		return vec4( 0., 0., 0., 0. );
	if( v >= 1.0 )
		return vec4( 1., 1., 1., 1. );
	float vuf;
	float af = modf( v * PackFactors.a, vuf );
	float bf = modf( vuf * ShiftRight8, vuf );
	float gf = modf( vuf * ShiftRight8, vuf );
	return vec4( vuf * Inv255, gf * PackUpscale, bf * PackUpscale, af );
}
vec3 packDepthToRGB( const in float v ) {
	if( v <= 0.0 )
		return vec3( 0., 0., 0. );
	if( v >= 1.0 )
		return vec3( 1., 1., 1. );
	float vuf;
	float bf = modf( v * PackFactors.b, vuf );
	float gf = modf( vuf * ShiftRight8, vuf );
	return vec3( vuf * Inv255, gf * PackUpscale, bf );
}
vec2 packDepthToRG( const in float v ) {
	if( v <= 0.0 )
		return vec2( 0., 0. );
	if( v >= 1.0 )
		return vec2( 1., 1. );
	float vuf;
	float gf = modf( v * 256., vuf );
	return vec2( vuf * Inv255, gf );
}
float unpackRGBAToDepth( const in vec4 v ) {
	return dot( v, UnpackFactors4 );
}
float unpackRGBToDepth( const in vec3 v ) {
	return dot( v, UnpackFactors3 );
}
float unpackRGToDepth( const in vec2 v ) {
	return v.r * UnpackFactors2.r + v.g * UnpackFactors2.g;
}
vec4 pack2HalfToRGBA( const in vec2 v ) {
	vec4 r = vec4( v.x, fract( v.x * 255.0 ), v.y, fract( v.y * 255.0 ) );
	return vec4( r.x - r.y / 255.0, r.y, r.z - r.w / 255.0, r.w );
}
vec2 unpackRGBATo2Half( const in vec4 v ) {
	return vec2( v.x + ( v.y / 255.0 ), v.z + ( v.w / 255.0 ) );
}
float viewZToOrthographicDepth( const in float viewZ, const in float near, const in float far ) {
	return ( viewZ + near ) / ( near - far );
}
float orthographicDepthToViewZ( const in float depth, const in float near, const in float far ) {
	return depth * ( near - far ) - near;
}
float viewZToPerspectiveDepth( const in float viewZ, const in float near, const in float far ) {
	return ( ( near + viewZ ) * far ) / ( ( far - near ) * viewZ );
}
float perspectiveDepthToViewZ( const in float depth, const in float near, const in float far ) {
	return ( near * far ) / ( ( far - near ) * depth - far );
}`,IS=`#ifdef PREMULTIPLIED_ALPHA
	gl_FragColor.rgb *= gl_FragColor.a;
#endif`,DS=`vec4 mvPosition = vec4( transformed, 1.0 );
#ifdef USE_BATCHING
	mvPosition = batchingMatrix * mvPosition;
#endif
#ifdef USE_INSTANCING
	mvPosition = instanceMatrix * mvPosition;
#endif
mvPosition = modelViewMatrix * mvPosition;
gl_Position = projectionMatrix * mvPosition;`,FS=`#ifdef DITHERING
	gl_FragColor.rgb = dithering( gl_FragColor.rgb );
#endif`,LS=`#ifdef DITHERING
	vec3 dithering( vec3 color ) {
		float grid_position = rand( gl_FragCoord.xy );
		vec3 dither_shift_RGB = vec3( 0.25 / 255.0, -0.25 / 255.0, 0.25 / 255.0 );
		dither_shift_RGB = mix( 2.0 * dither_shift_RGB, -2.0 * dither_shift_RGB, grid_position );
		return color + dither_shift_RGB;
	}
#endif`,US=`float roughnessFactor = roughness;
#ifdef USE_ROUGHNESSMAP
	vec4 texelRoughness = texture2D( roughnessMap, vRoughnessMapUv );
	roughnessFactor *= texelRoughness.g;
#endif`,NS=`#ifdef USE_ROUGHNESSMAP
	uniform sampler2D roughnessMap;
#endif`,OS=`#if NUM_SPOT_LIGHT_COORDS > 0
	varying vec4 vSpotLightCoord[ NUM_SPOT_LIGHT_COORDS ];
#endif
#if NUM_SPOT_LIGHT_MAPS > 0
	uniform sampler2D spotLightMap[ NUM_SPOT_LIGHT_MAPS ];
#endif
#ifdef USE_SHADOWMAP
	#if NUM_DIR_LIGHT_SHADOWS > 0
		uniform sampler2D directionalShadowMap[ NUM_DIR_LIGHT_SHADOWS ];
		varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];
		struct DirectionalLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];
	#endif
	#if NUM_SPOT_LIGHT_SHADOWS > 0
		uniform sampler2D spotShadowMap[ NUM_SPOT_LIGHT_SHADOWS ];
		struct SpotLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform SpotLightShadow spotLightShadows[ NUM_SPOT_LIGHT_SHADOWS ];
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
		uniform sampler2D pointShadowMap[ NUM_POINT_LIGHT_SHADOWS ];
		varying vec4 vPointShadowCoord[ NUM_POINT_LIGHT_SHADOWS ];
		struct PointLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
			float shadowCameraNear;
			float shadowCameraFar;
		};
		uniform PointLightShadow pointLightShadows[ NUM_POINT_LIGHT_SHADOWS ];
	#endif
	float texture2DCompare( sampler2D depths, vec2 uv, float compare ) {
		float depth = unpackRGBAToDepth( texture2D( depths, uv ) );
		#ifdef USE_REVERSED_DEPTH_BUFFER
			return step( depth, compare );
		#else
			return step( compare, depth );
		#endif
	}
	vec2 texture2DDistribution( sampler2D shadow, vec2 uv ) {
		return unpackRGBATo2Half( texture2D( shadow, uv ) );
	}
	float VSMShadow( sampler2D shadow, vec2 uv, float compare ) {
		float occlusion = 1.0;
		vec2 distribution = texture2DDistribution( shadow, uv );
		#ifdef USE_REVERSED_DEPTH_BUFFER
			float hard_shadow = step( distribution.x, compare );
		#else
			float hard_shadow = step( compare, distribution.x );
		#endif
		if ( hard_shadow != 1.0 ) {
			float distance = compare - distribution.x;
			float variance = max( 0.00000, distribution.y * distribution.y );
			float softness_probability = variance / (variance + distance * distance );			softness_probability = clamp( ( softness_probability - 0.3 ) / ( 0.95 - 0.3 ), 0.0, 1.0 );			occlusion = clamp( max( hard_shadow, softness_probability ), 0.0, 1.0 );
		}
		return occlusion;
	}
	float getShadow( sampler2D shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord ) {
		float shadow = 1.0;
		shadowCoord.xyz /= shadowCoord.w;
		shadowCoord.z += shadowBias;
		bool inFrustum = shadowCoord.x >= 0.0 && shadowCoord.x <= 1.0 && shadowCoord.y >= 0.0 && shadowCoord.y <= 1.0;
		bool frustumTest = inFrustum && shadowCoord.z <= 1.0;
		if ( frustumTest ) {
		#if defined( SHADOWMAP_TYPE_PCF )
			vec2 texelSize = vec2( 1.0 ) / shadowMapSize;
			float dx0 = - texelSize.x * shadowRadius;
			float dy0 = - texelSize.y * shadowRadius;
			float dx1 = + texelSize.x * shadowRadius;
			float dy1 = + texelSize.y * shadowRadius;
			float dx2 = dx0 / 2.0;
			float dy2 = dy0 / 2.0;
			float dx3 = dx1 / 2.0;
			float dy3 = dy1 / 2.0;
			shadow = (
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx0, dy0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx1, dy0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx2, dy2 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy2 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx3, dy2 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx0, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx2, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy, shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx3, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx1, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx2, dy3 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy3 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx3, dy3 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx0, dy1 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy1 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx1, dy1 ), shadowCoord.z )
			) * ( 1.0 / 17.0 );
		#elif defined( SHADOWMAP_TYPE_PCF_SOFT )
			vec2 texelSize = vec2( 1.0 ) / shadowMapSize;
			float dx = texelSize.x;
			float dy = texelSize.y;
			vec2 uv = shadowCoord.xy;
			vec2 f = fract( uv * shadowMapSize + 0.5 );
			uv -= f * texelSize;
			shadow = (
				texture2DCompare( shadowMap, uv, shadowCoord.z ) +
				texture2DCompare( shadowMap, uv + vec2( dx, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, uv + vec2( 0.0, dy ), shadowCoord.z ) +
				texture2DCompare( shadowMap, uv + texelSize, shadowCoord.z ) +
				mix( texture2DCompare( shadowMap, uv + vec2( -dx, 0.0 ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, 0.0 ), shadowCoord.z ),
					 f.x ) +
				mix( texture2DCompare( shadowMap, uv + vec2( -dx, dy ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, dy ), shadowCoord.z ),
					 f.x ) +
				mix( texture2DCompare( shadowMap, uv + vec2( 0.0, -dy ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( 0.0, 2.0 * dy ), shadowCoord.z ),
					 f.y ) +
				mix( texture2DCompare( shadowMap, uv + vec2( dx, -dy ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( dx, 2.0 * dy ), shadowCoord.z ),
					 f.y ) +
				mix( mix( texture2DCompare( shadowMap, uv + vec2( -dx, -dy ), shadowCoord.z ),
						  texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, -dy ), shadowCoord.z ),
						  f.x ),
					 mix( texture2DCompare( shadowMap, uv + vec2( -dx, 2.0 * dy ), shadowCoord.z ),
						  texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, 2.0 * dy ), shadowCoord.z ),
						  f.x ),
					 f.y )
			) * ( 1.0 / 9.0 );
		#elif defined( SHADOWMAP_TYPE_VSM )
			shadow = VSMShadow( shadowMap, shadowCoord.xy, shadowCoord.z );
		#else
			shadow = texture2DCompare( shadowMap, shadowCoord.xy, shadowCoord.z );
		#endif
		}
		return mix( 1.0, shadow, shadowIntensity );
	}
	vec2 cubeToUV( vec3 v, float texelSizeY ) {
		vec3 absV = abs( v );
		float scaleToCube = 1.0 / max( absV.x, max( absV.y, absV.z ) );
		absV *= scaleToCube;
		v *= scaleToCube * ( 1.0 - 2.0 * texelSizeY );
		vec2 planar = v.xy;
		float almostATexel = 1.5 * texelSizeY;
		float almostOne = 1.0 - almostATexel;
		if ( absV.z >= almostOne ) {
			if ( v.z > 0.0 )
				planar.x = 4.0 - v.x;
		} else if ( absV.x >= almostOne ) {
			float signX = sign( v.x );
			planar.x = v.z * signX + 2.0 * signX;
		} else if ( absV.y >= almostOne ) {
			float signY = sign( v.y );
			planar.x = v.x + 2.0 * signY + 2.0;
			planar.y = v.z * signY - 2.0;
		}
		return vec2( 0.125, 0.25 ) * planar + vec2( 0.375, 0.75 );
	}
	float getPointShadow( sampler2D shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord, float shadowCameraNear, float shadowCameraFar ) {
		float shadow = 1.0;
		vec3 lightToPosition = shadowCoord.xyz;
		
		float lightToPositionLength = length( lightToPosition );
		if ( lightToPositionLength - shadowCameraFar <= 0.0 && lightToPositionLength - shadowCameraNear >= 0.0 ) {
			float dp = ( lightToPositionLength - shadowCameraNear ) / ( shadowCameraFar - shadowCameraNear );			dp += shadowBias;
			vec3 bd3D = normalize( lightToPosition );
			vec2 texelSize = vec2( 1.0 ) / ( shadowMapSize * vec2( 4.0, 2.0 ) );
			#if defined( SHADOWMAP_TYPE_PCF ) || defined( SHADOWMAP_TYPE_PCF_SOFT ) || defined( SHADOWMAP_TYPE_VSM )
				vec2 offset = vec2( - 1, 1 ) * shadowRadius * texelSize.y;
				shadow = (
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xyy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yyy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xyx, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yyx, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xxy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yxy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xxx, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yxx, texelSize.y ), dp )
				) * ( 1.0 / 9.0 );
			#else
				shadow = texture2DCompare( shadowMap, cubeToUV( bd3D, texelSize.y ), dp );
			#endif
		}
		return mix( 1.0, shadow, shadowIntensity );
	}
#endif`,kS=`#if NUM_SPOT_LIGHT_COORDS > 0
	uniform mat4 spotLightMatrix[ NUM_SPOT_LIGHT_COORDS ];
	varying vec4 vSpotLightCoord[ NUM_SPOT_LIGHT_COORDS ];
#endif
#ifdef USE_SHADOWMAP
	#if NUM_DIR_LIGHT_SHADOWS > 0
		uniform mat4 directionalShadowMatrix[ NUM_DIR_LIGHT_SHADOWS ];
		varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];
		struct DirectionalLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];
	#endif
	#if NUM_SPOT_LIGHT_SHADOWS > 0
		struct SpotLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform SpotLightShadow spotLightShadows[ NUM_SPOT_LIGHT_SHADOWS ];
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
		uniform mat4 pointShadowMatrix[ NUM_POINT_LIGHT_SHADOWS ];
		varying vec4 vPointShadowCoord[ NUM_POINT_LIGHT_SHADOWS ];
		struct PointLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
			float shadowCameraNear;
			float shadowCameraFar;
		};
		uniform PointLightShadow pointLightShadows[ NUM_POINT_LIGHT_SHADOWS ];
	#endif
#endif`,BS=`#if ( defined( USE_SHADOWMAP ) && ( NUM_DIR_LIGHT_SHADOWS > 0 || NUM_POINT_LIGHT_SHADOWS > 0 ) ) || ( NUM_SPOT_LIGHT_COORDS > 0 )
	vec3 shadowWorldNormal = inverseTransformDirection( transformedNormal, viewMatrix );
	vec4 shadowWorldPosition;
#endif
#if defined( USE_SHADOWMAP )
	#if NUM_DIR_LIGHT_SHADOWS > 0
		#pragma unroll_loop_start
		for ( int i = 0; i < NUM_DIR_LIGHT_SHADOWS; i ++ ) {
			shadowWorldPosition = worldPosition + vec4( shadowWorldNormal * directionalLightShadows[ i ].shadowNormalBias, 0 );
			vDirectionalShadowCoord[ i ] = directionalShadowMatrix[ i ] * shadowWorldPosition;
		}
		#pragma unroll_loop_end
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
		#pragma unroll_loop_start
		for ( int i = 0; i < NUM_POINT_LIGHT_SHADOWS; i ++ ) {
			shadowWorldPosition = worldPosition + vec4( shadowWorldNormal * pointLightShadows[ i ].shadowNormalBias, 0 );
			vPointShadowCoord[ i ] = pointShadowMatrix[ i ] * shadowWorldPosition;
		}
		#pragma unroll_loop_end
	#endif
#endif
#if NUM_SPOT_LIGHT_COORDS > 0
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_SPOT_LIGHT_COORDS; i ++ ) {
		shadowWorldPosition = worldPosition;
		#if ( defined( USE_SHADOWMAP ) && UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS )
			shadowWorldPosition.xyz += shadowWorldNormal * spotLightShadows[ i ].shadowNormalBias;
		#endif
		vSpotLightCoord[ i ] = spotLightMatrix[ i ] * shadowWorldPosition;
	}
	#pragma unroll_loop_end
#endif`,zS=`float getShadowMask() {
	float shadow = 1.0;
	#ifdef USE_SHADOWMAP
	#if NUM_DIR_LIGHT_SHADOWS > 0
	DirectionalLightShadow directionalLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_DIR_LIGHT_SHADOWS; i ++ ) {
		directionalLight = directionalLightShadows[ i ];
		shadow *= receiveShadow ? getShadow( directionalShadowMap[ i ], directionalLight.shadowMapSize, directionalLight.shadowIntensity, directionalLight.shadowBias, directionalLight.shadowRadius, vDirectionalShadowCoord[ i ] ) : 1.0;
	}
	#pragma unroll_loop_end
	#endif
	#if NUM_SPOT_LIGHT_SHADOWS > 0
	SpotLightShadow spotLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_SPOT_LIGHT_SHADOWS; i ++ ) {
		spotLight = spotLightShadows[ i ];
		shadow *= receiveShadow ? getShadow( spotShadowMap[ i ], spotLight.shadowMapSize, spotLight.shadowIntensity, spotLight.shadowBias, spotLight.shadowRadius, vSpotLightCoord[ i ] ) : 1.0;
	}
	#pragma unroll_loop_end
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
	PointLightShadow pointLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_POINT_LIGHT_SHADOWS; i ++ ) {
		pointLight = pointLightShadows[ i ];
		shadow *= receiveShadow ? getPointShadow( pointShadowMap[ i ], pointLight.shadowMapSize, pointLight.shadowIntensity, pointLight.shadowBias, pointLight.shadowRadius, vPointShadowCoord[ i ], pointLight.shadowCameraNear, pointLight.shadowCameraFar ) : 1.0;
	}
	#pragma unroll_loop_end
	#endif
	#endif
	return shadow;
}`,VS=`#ifdef USE_SKINNING
	mat4 boneMatX = getBoneMatrix( skinIndex.x );
	mat4 boneMatY = getBoneMatrix( skinIndex.y );
	mat4 boneMatZ = getBoneMatrix( skinIndex.z );
	mat4 boneMatW = getBoneMatrix( skinIndex.w );
#endif`,HS=`#ifdef USE_SKINNING
	uniform mat4 bindMatrix;
	uniform mat4 bindMatrixInverse;
	uniform highp sampler2D boneTexture;
	mat4 getBoneMatrix( const in float i ) {
		int size = textureSize( boneTexture, 0 ).x;
		int j = int( i ) * 4;
		int x = j % size;
		int y = j / size;
		vec4 v1 = texelFetch( boneTexture, ivec2( x, y ), 0 );
		vec4 v2 = texelFetch( boneTexture, ivec2( x + 1, y ), 0 );
		vec4 v3 = texelFetch( boneTexture, ivec2( x + 2, y ), 0 );
		vec4 v4 = texelFetch( boneTexture, ivec2( x + 3, y ), 0 );
		return mat4( v1, v2, v3, v4 );
	}
#endif`,GS=`#ifdef USE_SKINNING
	vec4 skinVertex = bindMatrix * vec4( transformed, 1.0 );
	vec4 skinned = vec4( 0.0 );
	skinned += boneMatX * skinVertex * skinWeight.x;
	skinned += boneMatY * skinVertex * skinWeight.y;
	skinned += boneMatZ * skinVertex * skinWeight.z;
	skinned += boneMatW * skinVertex * skinWeight.w;
	transformed = ( bindMatrixInverse * skinned ).xyz;
#endif`,WS=`#ifdef USE_SKINNING
	mat4 skinMatrix = mat4( 0.0 );
	skinMatrix += skinWeight.x * boneMatX;
	skinMatrix += skinWeight.y * boneMatY;
	skinMatrix += skinWeight.z * boneMatZ;
	skinMatrix += skinWeight.w * boneMatW;
	skinMatrix = bindMatrixInverse * skinMatrix * bindMatrix;
	objectNormal = vec4( skinMatrix * vec4( objectNormal, 0.0 ) ).xyz;
	#ifdef USE_TANGENT
		objectTangent = vec4( skinMatrix * vec4( objectTangent, 0.0 ) ).xyz;
	#endif
#endif`,XS=`float specularStrength;
#ifdef USE_SPECULARMAP
	vec4 texelSpecular = texture2D( specularMap, vSpecularMapUv );
	specularStrength = texelSpecular.r;
#else
	specularStrength = 1.0;
#endif`,qS=`#ifdef USE_SPECULARMAP
	uniform sampler2D specularMap;
#endif`,$S=`#if defined( TONE_MAPPING )
	gl_FragColor.rgb = toneMapping( gl_FragColor.rgb );
#endif`,YS=`#ifndef saturate
#define saturate( a ) clamp( a, 0.0, 1.0 )
#endif
uniform float toneMappingExposure;
vec3 LinearToneMapping( vec3 color ) {
	return saturate( toneMappingExposure * color );
}
vec3 ReinhardToneMapping( vec3 color ) {
	color *= toneMappingExposure;
	return saturate( color / ( vec3( 1.0 ) + color ) );
}
vec3 CineonToneMapping( vec3 color ) {
	color *= toneMappingExposure;
	color = max( vec3( 0.0 ), color - 0.004 );
	return pow( ( color * ( 6.2 * color + 0.5 ) ) / ( color * ( 6.2 * color + 1.7 ) + 0.06 ), vec3( 2.2 ) );
}
vec3 RRTAndODTFit( vec3 v ) {
	vec3 a = v * ( v + 0.0245786 ) - 0.000090537;
	vec3 b = v * ( 0.983729 * v + 0.4329510 ) + 0.238081;
	return a / b;
}
vec3 ACESFilmicToneMapping( vec3 color ) {
	const mat3 ACESInputMat = mat3(
		vec3( 0.59719, 0.07600, 0.02840 ),		vec3( 0.35458, 0.90834, 0.13383 ),
		vec3( 0.04823, 0.01566, 0.83777 )
	);
	const mat3 ACESOutputMat = mat3(
		vec3(  1.60475, -0.10208, -0.00327 ),		vec3( -0.53108,  1.10813, -0.07276 ),
		vec3( -0.07367, -0.00605,  1.07602 )
	);
	color *= toneMappingExposure / 0.6;
	color = ACESInputMat * color;
	color = RRTAndODTFit( color );
	color = ACESOutputMat * color;
	return saturate( color );
}
const mat3 LINEAR_REC2020_TO_LINEAR_SRGB = mat3(
	vec3( 1.6605, - 0.1246, - 0.0182 ),
	vec3( - 0.5876, 1.1329, - 0.1006 ),
	vec3( - 0.0728, - 0.0083, 1.1187 )
);
const mat3 LINEAR_SRGB_TO_LINEAR_REC2020 = mat3(
	vec3( 0.6274, 0.0691, 0.0164 ),
	vec3( 0.3293, 0.9195, 0.0880 ),
	vec3( 0.0433, 0.0113, 0.8956 )
);
vec3 agxDefaultContrastApprox( vec3 x ) {
	vec3 x2 = x * x;
	vec3 x4 = x2 * x2;
	return + 15.5 * x4 * x2
		- 40.14 * x4 * x
		+ 31.96 * x4
		- 6.868 * x2 * x
		+ 0.4298 * x2
		+ 0.1191 * x
		- 0.00232;
}
vec3 AgXToneMapping( vec3 color ) {
	const mat3 AgXInsetMatrix = mat3(
		vec3( 0.856627153315983, 0.137318972929847, 0.11189821299995 ),
		vec3( 0.0951212405381588, 0.761241990602591, 0.0767994186031903 ),
		vec3( 0.0482516061458583, 0.101439036467562, 0.811302368396859 )
	);
	const mat3 AgXOutsetMatrix = mat3(
		vec3( 1.1271005818144368, - 0.1413297634984383, - 0.14132976349843826 ),
		vec3( - 0.11060664309660323, 1.157823702216272, - 0.11060664309660294 ),
		vec3( - 0.016493938717834573, - 0.016493938717834257, 1.2519364065950405 )
	);
	const float AgxMinEv = - 12.47393;	const float AgxMaxEv = 4.026069;
	color *= toneMappingExposure;
	color = LINEAR_SRGB_TO_LINEAR_REC2020 * color;
	color = AgXInsetMatrix * color;
	color = max( color, 1e-10 );	color = log2( color );
	color = ( color - AgxMinEv ) / ( AgxMaxEv - AgxMinEv );
	color = clamp( color, 0.0, 1.0 );
	color = agxDefaultContrastApprox( color );
	color = AgXOutsetMatrix * color;
	color = pow( max( vec3( 0.0 ), color ), vec3( 2.2 ) );
	color = LINEAR_REC2020_TO_LINEAR_SRGB * color;
	color = clamp( color, 0.0, 1.0 );
	return color;
}
vec3 NeutralToneMapping( vec3 color ) {
	const float StartCompression = 0.8 - 0.04;
	const float Desaturation = 0.15;
	color *= toneMappingExposure;
	float x = min( color.r, min( color.g, color.b ) );
	float offset = x < 0.08 ? x - 6.25 * x * x : 0.04;
	color -= offset;
	float peak = max( color.r, max( color.g, color.b ) );
	if ( peak < StartCompression ) return color;
	float d = 1. - StartCompression;
	float newPeak = 1. - d * d / ( peak + d - StartCompression );
	color *= newPeak / peak;
	float g = 1. - 1. / ( Desaturation * ( peak - newPeak ) + 1. );
	return mix( color, vec3( newPeak ), g );
}
vec3 CustomToneMapping( vec3 color ) { return color; }`,jS=`#ifdef USE_TRANSMISSION
	material.transmission = transmission;
	material.transmissionAlpha = 1.0;
	material.thickness = thickness;
	material.attenuationDistance = attenuationDistance;
	material.attenuationColor = attenuationColor;
	#ifdef USE_TRANSMISSIONMAP
		material.transmission *= texture2D( transmissionMap, vTransmissionMapUv ).r;
	#endif
	#ifdef USE_THICKNESSMAP
		material.thickness *= texture2D( thicknessMap, vThicknessMapUv ).g;
	#endif
	vec3 pos = vWorldPosition;
	vec3 v = normalize( cameraPosition - pos );
	vec3 n = inverseTransformDirection( normal, viewMatrix );
	vec4 transmitted = getIBLVolumeRefraction(
		n, v, material.roughness, material.diffuseColor, material.specularColor, material.specularF90,
		pos, modelMatrix, viewMatrix, projectionMatrix, material.dispersion, material.ior, material.thickness,
		material.attenuationColor, material.attenuationDistance );
	material.transmissionAlpha = mix( material.transmissionAlpha, transmitted.a, material.transmission );
	totalDiffuse = mix( totalDiffuse, transmitted.rgb, material.transmission );
#endif`,ZS=`#ifdef USE_TRANSMISSION
	uniform float transmission;
	uniform float thickness;
	uniform float attenuationDistance;
	uniform vec3 attenuationColor;
	#ifdef USE_TRANSMISSIONMAP
		uniform sampler2D transmissionMap;
	#endif
	#ifdef USE_THICKNESSMAP
		uniform sampler2D thicknessMap;
	#endif
	uniform vec2 transmissionSamplerSize;
	uniform sampler2D transmissionSamplerMap;
	uniform mat4 modelMatrix;
	uniform mat4 projectionMatrix;
	varying vec3 vWorldPosition;
	float w0( float a ) {
		return ( 1.0 / 6.0 ) * ( a * ( a * ( - a + 3.0 ) - 3.0 ) + 1.0 );
	}
	float w1( float a ) {
		return ( 1.0 / 6.0 ) * ( a *  a * ( 3.0 * a - 6.0 ) + 4.0 );
	}
	float w2( float a ){
		return ( 1.0 / 6.0 ) * ( a * ( a * ( - 3.0 * a + 3.0 ) + 3.0 ) + 1.0 );
	}
	float w3( float a ) {
		return ( 1.0 / 6.0 ) * ( a * a * a );
	}
	float g0( float a ) {
		return w0( a ) + w1( a );
	}
	float g1( float a ) {
		return w2( a ) + w3( a );
	}
	float h0( float a ) {
		return - 1.0 + w1( a ) / ( w0( a ) + w1( a ) );
	}
	float h1( float a ) {
		return 1.0 + w3( a ) / ( w2( a ) + w3( a ) );
	}
	vec4 bicubic( sampler2D tex, vec2 uv, vec4 texelSize, float lod ) {
		uv = uv * texelSize.zw + 0.5;
		vec2 iuv = floor( uv );
		vec2 fuv = fract( uv );
		float g0x = g0( fuv.x );
		float g1x = g1( fuv.x );
		float h0x = h0( fuv.x );
		float h1x = h1( fuv.x );
		float h0y = h0( fuv.y );
		float h1y = h1( fuv.y );
		vec2 p0 = ( vec2( iuv.x + h0x, iuv.y + h0y ) - 0.5 ) * texelSize.xy;
		vec2 p1 = ( vec2( iuv.x + h1x, iuv.y + h0y ) - 0.5 ) * texelSize.xy;
		vec2 p2 = ( vec2( iuv.x + h0x, iuv.y + h1y ) - 0.5 ) * texelSize.xy;
		vec2 p3 = ( vec2( iuv.x + h1x, iuv.y + h1y ) - 0.5 ) * texelSize.xy;
		return g0( fuv.y ) * ( g0x * textureLod( tex, p0, lod ) + g1x * textureLod( tex, p1, lod ) ) +
			g1( fuv.y ) * ( g0x * textureLod( tex, p2, lod ) + g1x * textureLod( tex, p3, lod ) );
	}
	vec4 textureBicubic( sampler2D sampler, vec2 uv, float lod ) {
		vec2 fLodSize = vec2( textureSize( sampler, int( lod ) ) );
		vec2 cLodSize = vec2( textureSize( sampler, int( lod + 1.0 ) ) );
		vec2 fLodSizeInv = 1.0 / fLodSize;
		vec2 cLodSizeInv = 1.0 / cLodSize;
		vec4 fSample = bicubic( sampler, uv, vec4( fLodSizeInv, fLodSize ), floor( lod ) );
		vec4 cSample = bicubic( sampler, uv, vec4( cLodSizeInv, cLodSize ), ceil( lod ) );
		return mix( fSample, cSample, fract( lod ) );
	}
	vec3 getVolumeTransmissionRay( const in vec3 n, const in vec3 v, const in float thickness, const in float ior, const in mat4 modelMatrix ) {
		vec3 refractionVector = refract( - v, normalize( n ), 1.0 / ior );
		vec3 modelScale;
		modelScale.x = length( vec3( modelMatrix[ 0 ].xyz ) );
		modelScale.y = length( vec3( modelMatrix[ 1 ].xyz ) );
		modelScale.z = length( vec3( modelMatrix[ 2 ].xyz ) );
		return normalize( refractionVector ) * thickness * modelScale;
	}
	float applyIorToRoughness( const in float roughness, const in float ior ) {
		return roughness * clamp( ior * 2.0 - 2.0, 0.0, 1.0 );
	}
	vec4 getTransmissionSample( const in vec2 fragCoord, const in float roughness, const in float ior ) {
		float lod = log2( transmissionSamplerSize.x ) * applyIorToRoughness( roughness, ior );
		return textureBicubic( transmissionSamplerMap, fragCoord.xy, lod );
	}
	vec3 volumeAttenuation( const in float transmissionDistance, const in vec3 attenuationColor, const in float attenuationDistance ) {
		if ( isinf( attenuationDistance ) ) {
			return vec3( 1.0 );
		} else {
			vec3 attenuationCoefficient = -log( attenuationColor ) / attenuationDistance;
			vec3 transmittance = exp( - attenuationCoefficient * transmissionDistance );			return transmittance;
		}
	}
	vec4 getIBLVolumeRefraction( const in vec3 n, const in vec3 v, const in float roughness, const in vec3 diffuseColor,
		const in vec3 specularColor, const in float specularF90, const in vec3 position, const in mat4 modelMatrix,
		const in mat4 viewMatrix, const in mat4 projMatrix, const in float dispersion, const in float ior, const in float thickness,
		const in vec3 attenuationColor, const in float attenuationDistance ) {
		vec4 transmittedLight;
		vec3 transmittance;
		#ifdef USE_DISPERSION
			float halfSpread = ( ior - 1.0 ) * 0.025 * dispersion;
			vec3 iors = vec3( ior - halfSpread, ior, ior + halfSpread );
			for ( int i = 0; i < 3; i ++ ) {
				vec3 transmissionRay = getVolumeTransmissionRay( n, v, thickness, iors[ i ], modelMatrix );
				vec3 refractedRayExit = position + transmissionRay;
				vec4 ndcPos = projMatrix * viewMatrix * vec4( refractedRayExit, 1.0 );
				vec2 refractionCoords = ndcPos.xy / ndcPos.w;
				refractionCoords += 1.0;
				refractionCoords /= 2.0;
				vec4 transmissionSample = getTransmissionSample( refractionCoords, roughness, iors[ i ] );
				transmittedLight[ i ] = transmissionSample[ i ];
				transmittedLight.a += transmissionSample.a;
				transmittance[ i ] = diffuseColor[ i ] * volumeAttenuation( length( transmissionRay ), attenuationColor, attenuationDistance )[ i ];
			}
			transmittedLight.a /= 3.0;
		#else
			vec3 transmissionRay = getVolumeTransmissionRay( n, v, thickness, ior, modelMatrix );
			vec3 refractedRayExit = position + transmissionRay;
			vec4 ndcPos = projMatrix * viewMatrix * vec4( refractedRayExit, 1.0 );
			vec2 refractionCoords = ndcPos.xy / ndcPos.w;
			refractionCoords += 1.0;
			refractionCoords /= 2.0;
			transmittedLight = getTransmissionSample( refractionCoords, roughness, ior );
			transmittance = diffuseColor * volumeAttenuation( length( transmissionRay ), attenuationColor, attenuationDistance );
		#endif
		vec3 attenuatedColor = transmittance * transmittedLight.rgb;
		vec3 F = EnvironmentBRDF( n, v, specularColor, specularF90, roughness );
		float transmittanceFactor = ( transmittance.r + transmittance.g + transmittance.b ) / 3.0;
		return vec4( ( 1.0 - F ) * attenuatedColor, 1.0 - ( 1.0 - transmittedLight.a ) * transmittanceFactor );
	}
#endif`,JS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
	varying vec2 vUv;
#endif
#ifdef USE_MAP
	varying vec2 vMapUv;
#endif
#ifdef USE_ALPHAMAP
	varying vec2 vAlphaMapUv;
#endif
#ifdef USE_LIGHTMAP
	varying vec2 vLightMapUv;
#endif
#ifdef USE_AOMAP
	varying vec2 vAoMapUv;
#endif
#ifdef USE_BUMPMAP
	varying vec2 vBumpMapUv;
#endif
#ifdef USE_NORMALMAP
	varying vec2 vNormalMapUv;
#endif
#ifdef USE_EMISSIVEMAP
	varying vec2 vEmissiveMapUv;
#endif
#ifdef USE_METALNESSMAP
	varying vec2 vMetalnessMapUv;
#endif
#ifdef USE_ROUGHNESSMAP
	varying vec2 vRoughnessMapUv;
#endif
#ifdef USE_ANISOTROPYMAP
	varying vec2 vAnisotropyMapUv;
#endif
#ifdef USE_CLEARCOATMAP
	varying vec2 vClearcoatMapUv;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	varying vec2 vClearcoatNormalMapUv;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	varying vec2 vClearcoatRoughnessMapUv;
#endif
#ifdef USE_IRIDESCENCEMAP
	varying vec2 vIridescenceMapUv;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	varying vec2 vIridescenceThicknessMapUv;
#endif
#ifdef USE_SHEEN_COLORMAP
	varying vec2 vSheenColorMapUv;
#endif
#ifdef USE_SHEEN_ROUGHNESSMAP
	varying vec2 vSheenRoughnessMapUv;
#endif
#ifdef USE_SPECULARMAP
	varying vec2 vSpecularMapUv;
#endif
#ifdef USE_SPECULAR_COLORMAP
	varying vec2 vSpecularColorMapUv;
#endif
#ifdef USE_SPECULAR_INTENSITYMAP
	varying vec2 vSpecularIntensityMapUv;
#endif
#ifdef USE_TRANSMISSIONMAP
	uniform mat3 transmissionMapTransform;
	varying vec2 vTransmissionMapUv;
#endif
#ifdef USE_THICKNESSMAP
	uniform mat3 thicknessMapTransform;
	varying vec2 vThicknessMapUv;
#endif`,KS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
	varying vec2 vUv;
#endif
#ifdef USE_MAP
	uniform mat3 mapTransform;
	varying vec2 vMapUv;
#endif
#ifdef USE_ALPHAMAP
	uniform mat3 alphaMapTransform;
	varying vec2 vAlphaMapUv;
#endif
#ifdef USE_LIGHTMAP
	uniform mat3 lightMapTransform;
	varying vec2 vLightMapUv;
#endif
#ifdef USE_AOMAP
	uniform mat3 aoMapTransform;
	varying vec2 vAoMapUv;
#endif
#ifdef USE_BUMPMAP
	uniform mat3 bumpMapTransform;
	varying vec2 vBumpMapUv;
#endif
#ifdef USE_NORMALMAP
	uniform mat3 normalMapTransform;
	varying vec2 vNormalMapUv;
#endif
#ifdef USE_DISPLACEMENTMAP
	uniform mat3 displacementMapTransform;
	varying vec2 vDisplacementMapUv;
#endif
#ifdef USE_EMISSIVEMAP
	uniform mat3 emissiveMapTransform;
	varying vec2 vEmissiveMapUv;
#endif
#ifdef USE_METALNESSMAP
	uniform mat3 metalnessMapTransform;
	varying vec2 vMetalnessMapUv;
#endif
#ifdef USE_ROUGHNESSMAP
	uniform mat3 roughnessMapTransform;
	varying vec2 vRoughnessMapUv;
#endif
#ifdef USE_ANISOTROPYMAP
	uniform mat3 anisotropyMapTransform;
	varying vec2 vAnisotropyMapUv;
#endif
#ifdef USE_CLEARCOATMAP
	uniform mat3 clearcoatMapTransform;
	varying vec2 vClearcoatMapUv;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	uniform mat3 clearcoatNormalMapTransform;
	varying vec2 vClearcoatNormalMapUv;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	uniform mat3 clearcoatRoughnessMapTransform;
	varying vec2 vClearcoatRoughnessMapUv;
#endif
#ifdef USE_SHEEN_COLORMAP
	uniform mat3 sheenColorMapTransform;
	varying vec2 vSheenColorMapUv;
#endif
#ifdef USE_SHEEN_ROUGHNESSMAP
	uniform mat3 sheenRoughnessMapTransform;
	varying vec2 vSheenRoughnessMapUv;
#endif
#ifdef USE_IRIDESCENCEMAP
	uniform mat3 iridescenceMapTransform;
	varying vec2 vIridescenceMapUv;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	uniform mat3 iridescenceThicknessMapTransform;
	varying vec2 vIridescenceThicknessMapUv;
#endif
#ifdef USE_SPECULARMAP
	uniform mat3 specularMapTransform;
	varying vec2 vSpecularMapUv;
#endif
#ifdef USE_SPECULAR_COLORMAP
	uniform mat3 specularColorMapTransform;
	varying vec2 vSpecularColorMapUv;
#endif
#ifdef USE_SPECULAR_INTENSITYMAP
	uniform mat3 specularIntensityMapTransform;
	varying vec2 vSpecularIntensityMapUv;
#endif
#ifdef USE_TRANSMISSIONMAP
	uniform mat3 transmissionMapTransform;
	varying vec2 vTransmissionMapUv;
#endif
#ifdef USE_THICKNESSMAP
	uniform mat3 thicknessMapTransform;
	varying vec2 vThicknessMapUv;
#endif`,QS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
	vUv = vec3( uv, 1 ).xy;
#endif
#ifdef USE_MAP
	vMapUv = ( mapTransform * vec3( MAP_UV, 1 ) ).xy;
#endif
#ifdef USE_ALPHAMAP
	vAlphaMapUv = ( alphaMapTransform * vec3( ALPHAMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_LIGHTMAP
	vLightMapUv = ( lightMapTransform * vec3( LIGHTMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_AOMAP
	vAoMapUv = ( aoMapTransform * vec3( AOMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_BUMPMAP
	vBumpMapUv = ( bumpMapTransform * vec3( BUMPMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_NORMALMAP
	vNormalMapUv = ( normalMapTransform * vec3( NORMALMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_DISPLACEMENTMAP
	vDisplacementMapUv = ( displacementMapTransform * vec3( DISPLACEMENTMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_EMISSIVEMAP
	vEmissiveMapUv = ( emissiveMapTransform * vec3( EMISSIVEMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_METALNESSMAP
	vMetalnessMapUv = ( metalnessMapTransform * vec3( METALNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_ROUGHNESSMAP
	vRoughnessMapUv = ( roughnessMapTransform * vec3( ROUGHNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_ANISOTROPYMAP
	vAnisotropyMapUv = ( anisotropyMapTransform * vec3( ANISOTROPYMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_CLEARCOATMAP
	vClearcoatMapUv = ( clearcoatMapTransform * vec3( CLEARCOATMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	vClearcoatNormalMapUv = ( clearcoatNormalMapTransform * vec3( CLEARCOAT_NORMALMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	vClearcoatRoughnessMapUv = ( clearcoatRoughnessMapTransform * vec3( CLEARCOAT_ROUGHNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_IRIDESCENCEMAP
	vIridescenceMapUv = ( iridescenceMapTransform * vec3( IRIDESCENCEMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	vIridescenceThicknessMapUv = ( iridescenceThicknessMapTransform * vec3( IRIDESCENCE_THICKNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SHEEN_COLORMAP
	vSheenColorMapUv = ( sheenColorMapTransform * vec3( SHEEN_COLORMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SHEEN_ROUGHNESSMAP
	vSheenRoughnessMapUv = ( sheenRoughnessMapTransform * vec3( SHEEN_ROUGHNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SPECULARMAP
	vSpecularMapUv = ( specularMapTransform * vec3( SPECULARMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SPECULAR_COLORMAP
	vSpecularColorMapUv = ( specularColorMapTransform * vec3( SPECULAR_COLORMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SPECULAR_INTENSITYMAP
	vSpecularIntensityMapUv = ( specularIntensityMapTransform * vec3( SPECULAR_INTENSITYMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_TRANSMISSIONMAP
	vTransmissionMapUv = ( transmissionMapTransform * vec3( TRANSMISSIONMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_THICKNESSMAP
	vThicknessMapUv = ( thicknessMapTransform * vec3( THICKNESSMAP_UV, 1 ) ).xy;
#endif`,tM=`#if defined( USE_ENVMAP ) || defined( DISTANCE ) || defined ( USE_SHADOWMAP ) || defined ( USE_TRANSMISSION ) || NUM_SPOT_LIGHT_COORDS > 0
	vec4 worldPosition = vec4( transformed, 1.0 );
	#ifdef USE_BATCHING
		worldPosition = batchingMatrix * worldPosition;
	#endif
	#ifdef USE_INSTANCING
		worldPosition = instanceMatrix * worldPosition;
	#endif
	worldPosition = modelMatrix * worldPosition;
#endif`,eM=`varying vec2 vUv;
uniform mat3 uvTransform;
void main() {
	vUv = ( uvTransform * vec3( uv, 1 ) ).xy;
	gl_Position = vec4( position.xy, 1.0, 1.0 );
}`,nM=`uniform sampler2D t2D;
uniform float backgroundIntensity;
varying vec2 vUv;
void main() {
	vec4 texColor = texture2D( t2D, vUv );
	#ifdef DECODE_VIDEO_TEXTURE
		texColor = vec4( mix( pow( texColor.rgb * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), texColor.rgb * 0.0773993808, vec3( lessThanEqual( texColor.rgb, vec3( 0.04045 ) ) ) ), texColor.w );
	#endif
	texColor.rgb *= backgroundIntensity;
	gl_FragColor = texColor;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,iM=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,rM=`#ifdef ENVMAP_TYPE_CUBE
	uniform samplerCube envMap;
#elif defined( ENVMAP_TYPE_CUBE_UV )
	uniform sampler2D envMap;
#endif
uniform float flipEnvMap;
uniform float backgroundBlurriness;
uniform float backgroundIntensity;
uniform mat3 backgroundRotation;
varying vec3 vWorldDirection;
#include <cube_uv_reflection_fragment>
void main() {
	#ifdef ENVMAP_TYPE_CUBE
		vec4 texColor = textureCube( envMap, backgroundRotation * vec3( flipEnvMap * vWorldDirection.x, vWorldDirection.yz ) );
	#elif defined( ENVMAP_TYPE_CUBE_UV )
		vec4 texColor = textureCubeUV( envMap, backgroundRotation * vWorldDirection, backgroundBlurriness );
	#else
		vec4 texColor = vec4( 0.0, 0.0, 0.0, 1.0 );
	#endif
	texColor.rgb *= backgroundIntensity;
	gl_FragColor = texColor;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,sM=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,oM=`uniform samplerCube tCube;
uniform float tFlip;
uniform float opacity;
varying vec3 vWorldDirection;
void main() {
	vec4 texColor = textureCube( tCube, vec3( tFlip * vWorldDirection.x, vWorldDirection.yz ) );
	gl_FragColor = texColor;
	gl_FragColor.a *= opacity;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,aM=`#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
varying vec2 vHighPrecisionZW;
void main() {
	#include <uv_vertex>
	#include <batching_vertex>
	#include <skinbase_vertex>
	#include <morphinstance_vertex>
	#ifdef USE_DISPLACEMENTMAP
		#include <beginnormal_vertex>
		#include <morphnormal_vertex>
		#include <skinnormal_vertex>
	#endif
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vHighPrecisionZW = gl_Position.zw;
}`,cM=`#if DEPTH_PACKING == 3200
	uniform float opacity;
#endif
#include <common>
#include <packing>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
varying vec2 vHighPrecisionZW;
void main() {
	vec4 diffuseColor = vec4( 1.0 );
	#include <clipping_planes_fragment>
	#if DEPTH_PACKING == 3200
		diffuseColor.a = opacity;
	#endif
	#include <map_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <logdepthbuf_fragment>
	#ifdef USE_REVERSED_DEPTH_BUFFER
		float fragCoordZ = vHighPrecisionZW[ 0 ] / vHighPrecisionZW[ 1 ];
	#else
		float fragCoordZ = 0.5 * vHighPrecisionZW[ 0 ] / vHighPrecisionZW[ 1 ] + 0.5;
	#endif
	#if DEPTH_PACKING == 3200
		gl_FragColor = vec4( vec3( 1.0 - fragCoordZ ), opacity );
	#elif DEPTH_PACKING == 3201
		gl_FragColor = packDepthToRGBA( fragCoordZ );
	#elif DEPTH_PACKING == 3202
		gl_FragColor = vec4( packDepthToRGB( fragCoordZ ), 1.0 );
	#elif DEPTH_PACKING == 3203
		gl_FragColor = vec4( packDepthToRG( fragCoordZ ), 0.0, 1.0 );
	#endif
}`,lM=`#define DISTANCE
varying vec3 vWorldPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <batching_vertex>
	#include <skinbase_vertex>
	#include <morphinstance_vertex>
	#ifdef USE_DISPLACEMENTMAP
		#include <beginnormal_vertex>
		#include <morphnormal_vertex>
		#include <skinnormal_vertex>
	#endif
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <worldpos_vertex>
	#include <clipping_planes_vertex>
	vWorldPosition = worldPosition.xyz;
}`,hM=`#define DISTANCE
uniform vec3 referencePosition;
uniform float nearDistance;
uniform float farDistance;
varying vec3 vWorldPosition;
#include <common>
#include <packing>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <clipping_planes_pars_fragment>
void main () {
	vec4 diffuseColor = vec4( 1.0 );
	#include <clipping_planes_fragment>
	#include <map_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	float dist = length( vWorldPosition - referencePosition );
	dist = ( dist - nearDistance ) / ( farDistance - nearDistance );
	dist = saturate( dist );
	gl_FragColor = packDepthToRGBA( dist );
}`,uM=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
}`,fM=`uniform sampler2D tEquirect;
varying vec3 vWorldDirection;
#include <common>
void main() {
	vec3 direction = normalize( vWorldDirection );
	vec2 sampleUV = equirectUv( direction );
	gl_FragColor = texture2D( tEquirect, sampleUV );
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,dM=`uniform float scale;
attribute float lineDistance;
varying float vLineDistance;
#include <common>
#include <uv_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	vLineDistance = scale * lineDistance;
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <fog_vertex>
}`,pM=`uniform vec3 diffuse;
uniform float opacity;
uniform float dashSize;
uniform float totalSize;
varying float vLineDistance;
#include <common>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <fog_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	if ( mod( vLineDistance, totalSize ) > dashSize ) {
		discard;
	}
	vec3 outgoingLight = vec3( 0.0 );
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	outgoingLight = diffuseColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
}`,mM=`#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#if defined ( USE_ENVMAP ) || defined ( USE_SKINNING )
		#include <beginnormal_vertex>
		#include <morphnormal_vertex>
		#include <skinbase_vertex>
		#include <skinnormal_vertex>
		#include <defaultnormal_vertex>
	#endif
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <worldpos_vertex>
	#include <envmap_vertex>
	#include <fog_vertex>
}`,gM=`uniform vec3 diffuse;
uniform float opacity;
#ifndef FLAT_SHADED
	varying vec3 vNormal;
#endif
#include <common>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <fog_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	#ifdef USE_LIGHTMAP
		vec4 lightMapTexel = texture2D( lightMap, vLightMapUv );
		reflectedLight.indirectDiffuse += lightMapTexel.rgb * lightMapIntensity * RECIPROCAL_PI;
	#else
		reflectedLight.indirectDiffuse += vec3( 1.0 );
	#endif
	#include <aomap_fragment>
	reflectedLight.indirectDiffuse *= diffuseColor.rgb;
	vec3 outgoingLight = reflectedLight.indirectDiffuse;
	#include <envmap_fragment>
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,_M=`#define LAMBERT
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <envmap_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,vM=`#define LAMBERT
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float opacity;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_lambert_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_lambert_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + totalEmissiveRadiance;
	#include <envmap_fragment>
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,yM=`#define MATCAP
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <color_pars_vertex>
#include <displacementmap_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <fog_vertex>
	vViewPosition = - mvPosition.xyz;
}`,xM=`#define MATCAP
uniform vec3 diffuse;
uniform float opacity;
uniform sampler2D matcap;
varying vec3 vViewPosition;
#include <common>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <fog_pars_fragment>
#include <normal_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	vec3 viewDir = normalize( vViewPosition );
	vec3 x = normalize( vec3( viewDir.z, 0.0, - viewDir.x ) );
	vec3 y = cross( viewDir, x );
	vec2 uv = vec2( dot( x, normal ), dot( y, normal ) ) * 0.495 + 0.5;
	#ifdef USE_MATCAP
		vec4 matcapColor = texture2D( matcap, uv );
	#else
		vec4 matcapColor = vec4( vec3( mix( 0.2, 0.8, uv.y ) ), 1.0 );
	#endif
	vec3 outgoingLight = diffuseColor.rgb * matcapColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,bM=`#define NORMAL
#if defined( FLAT_SHADED ) || defined( USE_BUMPMAP ) || defined( USE_NORMALMAP_TANGENTSPACE )
	varying vec3 vViewPosition;
#endif
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphinstance_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
#if defined( FLAT_SHADED ) || defined( USE_BUMPMAP ) || defined( USE_NORMALMAP_TANGENTSPACE )
	vViewPosition = - mvPosition.xyz;
#endif
}`,SM=`#define NORMAL
uniform float opacity;
#if defined( FLAT_SHADED ) || defined( USE_BUMPMAP ) || defined( USE_NORMALMAP_TANGENTSPACE )
	varying vec3 vViewPosition;
#endif
#include <packing>
#include <uv_pars_fragment>
#include <normal_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( 0.0, 0.0, 0.0, opacity );
	#include <clipping_planes_fragment>
	#include <logdepthbuf_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	gl_FragColor = vec4( packNormalToRGB( normal ), diffuseColor.a );
	#ifdef OPAQUE
		gl_FragColor.a = 1.0;
	#endif
}`,MM=`#define PHONG
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphinstance_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <envmap_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,wM=`#define PHONG
uniform vec3 diffuse;
uniform vec3 emissive;
uniform vec3 specular;
uniform float shininess;
uniform float opacity;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_phong_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_phong_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + reflectedLight.directSpecular + reflectedLight.indirectSpecular + totalEmissiveRadiance;
	#include <envmap_fragment>
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,EM=`#define STANDARD
varying vec3 vViewPosition;
#ifdef USE_TRANSMISSION
	varying vec3 vWorldPosition;
#endif
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
#ifdef USE_TRANSMISSION
	vWorldPosition = worldPosition.xyz;
#endif
}`,TM=`#define STANDARD
#ifdef PHYSICAL
	#define IOR
	#define USE_SPECULAR
#endif
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float roughness;
uniform float metalness;
uniform float opacity;
#ifdef IOR
	uniform float ior;
#endif
#ifdef USE_SPECULAR
	uniform float specularIntensity;
	uniform vec3 specularColor;
	#ifdef USE_SPECULAR_COLORMAP
		uniform sampler2D specularColorMap;
	#endif
	#ifdef USE_SPECULAR_INTENSITYMAP
		uniform sampler2D specularIntensityMap;
	#endif
#endif
#ifdef USE_CLEARCOAT
	uniform float clearcoat;
	uniform float clearcoatRoughness;
#endif
#ifdef USE_DISPERSION
	uniform float dispersion;
#endif
#ifdef USE_IRIDESCENCE
	uniform float iridescence;
	uniform float iridescenceIOR;
	uniform float iridescenceThicknessMinimum;
	uniform float iridescenceThicknessMaximum;
#endif
#ifdef USE_SHEEN
	uniform vec3 sheenColor;
	uniform float sheenRoughness;
	#ifdef USE_SHEEN_COLORMAP
		uniform sampler2D sheenColorMap;
	#endif
	#ifdef USE_SHEEN_ROUGHNESSMAP
		uniform sampler2D sheenRoughnessMap;
	#endif
#endif
#ifdef USE_ANISOTROPY
	uniform vec2 anisotropyVector;
	#ifdef USE_ANISOTROPYMAP
		uniform sampler2D anisotropyMap;
	#endif
#endif
varying vec3 vViewPosition;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <iridescence_fragment>
#include <cube_uv_reflection_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_physical_pars_fragment>
#include <fog_pars_fragment>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_physical_pars_fragment>
#include <transmission_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <clearcoat_pars_fragment>
#include <iridescence_pars_fragment>
#include <roughnessmap_pars_fragment>
#include <metalnessmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <roughnessmap_fragment>
	#include <metalnessmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <clearcoat_normal_fragment_begin>
	#include <clearcoat_normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_physical_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 totalDiffuse = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse;
	vec3 totalSpecular = reflectedLight.directSpecular + reflectedLight.indirectSpecular;
	#include <transmission_fragment>
	vec3 outgoingLight = totalDiffuse + totalSpecular + totalEmissiveRadiance;
	#ifdef USE_SHEEN
		float sheenEnergyComp = 1.0 - 0.157 * max3( material.sheenColor );
		outgoingLight = outgoingLight * sheenEnergyComp + sheenSpecularDirect + sheenSpecularIndirect;
	#endif
	#ifdef USE_CLEARCOAT
		float dotNVcc = saturate( dot( geometryClearcoatNormal, geometryViewDir ) );
		vec3 Fcc = F_Schlick( material.clearcoatF0, material.clearcoatF90, dotNVcc );
		outgoingLight = outgoingLight * ( 1.0 - material.clearcoat * Fcc ) + ( clearcoatSpecularDirect + clearcoatSpecularIndirect ) * material.clearcoat;
	#endif
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,AM=`#define TOON
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,CM=`#define TOON
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float opacity;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <gradientmap_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_toon_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_toon_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + totalEmissiveRadiance;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,RM=`uniform float size;
uniform float scale;
#include <common>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
#ifdef USE_POINTS_UV
	varying vec2 vUv;
	uniform mat3 uvTransform;
#endif
void main() {
	#ifdef USE_POINTS_UV
		vUv = ( uvTransform * vec3( uv, 1 ) ).xy;
	#endif
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <project_vertex>
	gl_PointSize = size;
	#ifdef USE_SIZEATTENUATION
		bool isPerspective = isPerspectiveMatrix( projectionMatrix );
		if ( isPerspective ) gl_PointSize *= ( scale / - mvPosition.z );
	#endif
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <worldpos_vertex>
	#include <fog_vertex>
}`,PM=`uniform vec3 diffuse;
uniform float opacity;
#include <common>
#include <color_pars_fragment>
#include <map_particle_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <fog_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	vec3 outgoingLight = vec3( 0.0 );
	#include <logdepthbuf_fragment>
	#include <map_particle_fragment>
	#include <color_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	outgoingLight = diffuseColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
}`,IM=`#include <common>
#include <batching_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <shadowmap_pars_vertex>
void main() {
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphinstance_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <worldpos_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,DM=`uniform vec3 color;
uniform float opacity;
#include <common>
#include <packing>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <logdepthbuf_pars_fragment>
#include <shadowmap_pars_fragment>
#include <shadowmask_pars_fragment>
void main() {
	#include <logdepthbuf_fragment>
	gl_FragColor = vec4( color, opacity * ( 1.0 - getShadowMask() ) );
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
}`,FM=`uniform float rotation;
uniform vec2 center;
#include <common>
#include <uv_pars_vertex>
#include <fog_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	vec4 mvPosition = modelViewMatrix[ 3 ];
	vec2 scale = vec2( length( modelMatrix[ 0 ].xyz ), length( modelMatrix[ 1 ].xyz ) );
	#ifndef USE_SIZEATTENUATION
		bool isPerspective = isPerspectiveMatrix( projectionMatrix );
		if ( isPerspective ) scale *= - mvPosition.z;
	#endif
	vec2 alignedPosition = ( position.xy - ( center - vec2( 0.5 ) ) ) * scale;
	vec2 rotatedPosition;
	rotatedPosition.x = cos( rotation ) * alignedPosition.x - sin( rotation ) * alignedPosition.y;
	rotatedPosition.y = sin( rotation ) * alignedPosition.x + cos( rotation ) * alignedPosition.y;
	mvPosition.xy += rotatedPosition;
	gl_Position = projectionMatrix * mvPosition;
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <fog_vertex>
}`,LM=`uniform vec3 diffuse;
uniform float opacity;
#include <common>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <fog_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	vec3 outgoingLight = vec3( 0.0 );
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	outgoingLight = diffuseColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
}`,ve={alphahash_fragment:nb,alphahash_pars_fragment:ib,alphamap_fragment:rb,alphamap_pars_fragment:sb,alphatest_fragment:ob,alphatest_pars_fragment:ab,aomap_fragment:cb,aomap_pars_fragment:lb,batching_pars_vertex:hb,batching_vertex:ub,begin_vertex:fb,beginnormal_vertex:db,bsdfs:pb,iridescence_fragment:mb,bumpmap_pars_fragment:gb,clipping_planes_fragment:_b,clipping_planes_pars_fragment:vb,clipping_planes_pars_vertex:yb,clipping_planes_vertex:xb,color_fragment:bb,color_pars_fragment:Sb,color_pars_vertex:Mb,color_vertex:wb,common:Eb,cube_uv_reflection_fragment:Tb,defaultnormal_vertex:Ab,displacementmap_pars_vertex:Cb,displacementmap_vertex:Rb,emissivemap_fragment:Pb,emissivemap_pars_fragment:Ib,colorspace_fragment:Db,colorspace_pars_fragment:Fb,envmap_fragment:Lb,envmap_common_pars_fragment:Ub,envmap_pars_fragment:Nb,envmap_pars_vertex:Ob,envmap_physical_pars_fragment:Yb,envmap_vertex:kb,fog_vertex:Bb,fog_pars_vertex:zb,fog_fragment:Vb,fog_pars_fragment:Hb,gradientmap_pars_fragment:Gb,lightmap_pars_fragment:Wb,lights_lambert_fragment:Xb,lights_lambert_pars_fragment:qb,lights_pars_begin:$b,lights_toon_fragment:jb,lights_toon_pars_fragment:Zb,lights_phong_fragment:Jb,lights_phong_pars_fragment:Kb,lights_physical_fragment:Qb,lights_physical_pars_fragment:tS,lights_fragment_begin:eS,lights_fragment_maps:nS,lights_fragment_end:iS,logdepthbuf_fragment:rS,logdepthbuf_pars_fragment:sS,logdepthbuf_pars_vertex:oS,logdepthbuf_vertex:aS,map_fragment:cS,map_pars_fragment:lS,map_particle_fragment:hS,map_particle_pars_fragment:uS,metalnessmap_fragment:fS,metalnessmap_pars_fragment:dS,morphinstance_vertex:pS,morphcolor_vertex:mS,morphnormal_vertex:gS,morphtarget_pars_vertex:_S,morphtarget_vertex:vS,normal_fragment_begin:yS,normal_fragment_maps:xS,normal_pars_fragment:bS,normal_pars_vertex:SS,normal_vertex:MS,normalmap_pars_fragment:wS,clearcoat_normal_fragment_begin:ES,clearcoat_normal_fragment_maps:TS,clearcoat_pars_fragment:AS,iridescence_pars_fragment:CS,opaque_fragment:RS,packing:PS,premultiplied_alpha_fragment:IS,project_vertex:DS,dithering_fragment:FS,dithering_pars_fragment:LS,roughnessmap_fragment:US,roughnessmap_pars_fragment:NS,shadowmap_pars_fragment:OS,shadowmap_pars_vertex:kS,shadowmap_vertex:BS,shadowmask_pars_fragment:zS,skinbase_vertex:VS,skinning_pars_vertex:HS,skinning_vertex:GS,skinnormal_vertex:WS,specularmap_fragment:XS,specularmap_pars_fragment:qS,tonemapping_fragment:$S,tonemapping_pars_fragment:YS,transmission_fragment:jS,transmission_pars_fragment:ZS,uv_pars_fragment:JS,uv_pars_vertex:KS,uv_vertex:QS,worldpos_vertex:tM,background_vert:eM,background_frag:nM,backgroundCube_vert:iM,backgroundCube_frag:rM,cube_vert:sM,cube_frag:oM,depth_vert:aM,depth_frag:cM,distanceRGBA_vert:lM,distanceRGBA_frag:hM,equirect_vert:uM,equirect_frag:fM,linedashed_vert:dM,linedashed_frag:pM,meshbasic_vert:mM,meshbasic_frag:gM,meshlambert_vert:_M,meshlambert_frag:vM,meshmatcap_vert:yM,meshmatcap_frag:xM,meshnormal_vert:bM,meshnormal_frag:SM,meshphong_vert:MM,meshphong_frag:wM,meshphysical_vert:EM,meshphysical_frag:TM,meshtoon_vert:AM,meshtoon_frag:CM,points_vert:RM,points_frag:PM,shadow_vert:IM,shadow_frag:DM,sprite_vert:FM,sprite_frag:LM},Vt={common:{diffuse:{value:new qt(16777215)},opacity:{value:1},map:{value:null},mapTransform:{value:new _e},alphaMap:{value:null},alphaMapTransform:{value:new _e},alphaTest:{value:0}},specularmap:{specularMap:{value:null},specularMapTransform:{value:new _e}},envmap:{envMap:{value:null},envMapRotation:{value:new _e},flipEnvMap:{value:-1},reflectivity:{value:1},ior:{value:1.5},refractionRatio:{value:.98}},aomap:{aoMap:{value:null},aoMapIntensity:{value:1},aoMapTransform:{value:new _e}},lightmap:{lightMap:{value:null},lightMapIntensity:{value:1},lightMapTransform:{value:new _e}},bumpmap:{bumpMap:{value:null},bumpMapTransform:{value:new _e},bumpScale:{value:1}},normalmap:{normalMap:{value:null},normalMapTransform:{value:new _e},normalScale:{value:new me(1,1)}},displacementmap:{displacementMap:{value:null},displacementMapTransform:{value:new _e},displacementScale:{value:1},displacementBias:{value:0}},emissivemap:{emissiveMap:{value:null},emissiveMapTransform:{value:new _e}},metalnessmap:{metalnessMap:{value:null},metalnessMapTransform:{value:new _e}},roughnessmap:{roughnessMap:{value:null},roughnessMapTransform:{value:new _e}},gradientmap:{gradientMap:{value:null}},fog:{fogDensity:{value:25e-5},fogNear:{value:1},fogFar:{value:2e3},fogColor:{value:new qt(16777215)}},lights:{ambientLightColor:{value:[]},lightProbe:{value:[]},directionalLights:{value:[],properties:{direction:{},color:{}}},directionalLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},directionalShadowMap:{value:[]},directionalShadowMatrix:{value:[]},spotLights:{value:[],properties:{color:{},position:{},direction:{},distance:{},coneCos:{},penumbraCos:{},decay:{}}},spotLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},spotLightMap:{value:[]},spotShadowMap:{value:[]},spotLightMatrix:{value:[]},pointLights:{value:[],properties:{color:{},position:{},decay:{},distance:{}}},pointLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{},shadowCameraNear:{},shadowCameraFar:{}}},pointShadowMap:{value:[]},pointShadowMatrix:{value:[]},hemisphereLights:{value:[],properties:{direction:{},skyColor:{},groundColor:{}}},rectAreaLights:{value:[],properties:{color:{},position:{},width:{},height:{}}},ltc_1:{value:null},ltc_2:{value:null}},points:{diffuse:{value:new qt(16777215)},opacity:{value:1},size:{value:1},scale:{value:1},map:{value:null},alphaMap:{value:null},alphaMapTransform:{value:new _e},alphaTest:{value:0},uvTransform:{value:new _e}},sprite:{diffuse:{value:new qt(16777215)},opacity:{value:1},center:{value:new me(.5,.5)},rotation:{value:0},map:{value:null},mapTransform:{value:new _e},alphaMap:{value:null},alphaMapTransform:{value:new _e},alphaTest:{value:0}}},Yi={basic:{uniforms:bn([Vt.common,Vt.specularmap,Vt.envmap,Vt.aomap,Vt.lightmap,Vt.fog]),vertexShader:ve.meshbasic_vert,fragmentShader:ve.meshbasic_frag},lambert:{uniforms:bn([Vt.common,Vt.specularmap,Vt.envmap,Vt.aomap,Vt.lightmap,Vt.emissivemap,Vt.bumpmap,Vt.normalmap,Vt.displacementmap,Vt.fog,Vt.lights,{emissive:{value:new qt(0)}}]),vertexShader:ve.meshlambert_vert,fragmentShader:ve.meshlambert_frag},phong:{uniforms:bn([Vt.common,Vt.specularmap,Vt.envmap,Vt.aomap,Vt.lightmap,Vt.emissivemap,Vt.bumpmap,Vt.normalmap,Vt.displacementmap,Vt.fog,Vt.lights,{emissive:{value:new qt(0)},specular:{value:new qt(1118481)},shininess:{value:30}}]),vertexShader:ve.meshphong_vert,fragmentShader:ve.meshphong_frag},standard:{uniforms:bn([Vt.common,Vt.envmap,Vt.aomap,Vt.lightmap,Vt.emissivemap,Vt.bumpmap,Vt.normalmap,Vt.displacementmap,Vt.roughnessmap,Vt.metalnessmap,Vt.fog,Vt.lights,{emissive:{value:new qt(0)},roughness:{value:1},metalness:{value:0},envMapIntensity:{value:1}}]),vertexShader:ve.meshphysical_vert,fragmentShader:ve.meshphysical_frag},toon:{uniforms:bn([Vt.common,Vt.aomap,Vt.lightmap,Vt.emissivemap,Vt.bumpmap,Vt.normalmap,Vt.displacementmap,Vt.gradientmap,Vt.fog,Vt.lights,{emissive:{value:new qt(0)}}]),vertexShader:ve.meshtoon_vert,fragmentShader:ve.meshtoon_frag},matcap:{uniforms:bn([Vt.common,Vt.bumpmap,Vt.normalmap,Vt.displacementmap,Vt.fog,{matcap:{value:null}}]),vertexShader:ve.meshmatcap_vert,fragmentShader:ve.meshmatcap_frag},points:{uniforms:bn([Vt.points,Vt.fog]),vertexShader:ve.points_vert,fragmentShader:ve.points_frag},dashed:{uniforms:bn([Vt.common,Vt.fog,{scale:{value:1},dashSize:{value:1},totalSize:{value:2}}]),vertexShader:ve.linedashed_vert,fragmentShader:ve.linedashed_frag},depth:{uniforms:bn([Vt.common,Vt.displacementmap]),vertexShader:ve.depth_vert,fragmentShader:ve.depth_frag},normal:{uniforms:bn([Vt.common,Vt.bumpmap,Vt.normalmap,Vt.displacementmap,{opacity:{value:1}}]),vertexShader:ve.meshnormal_vert,fragmentShader:ve.meshnormal_frag},sprite:{uniforms:bn([Vt.sprite,Vt.fog]),vertexShader:ve.sprite_vert,fragmentShader:ve.sprite_frag},background:{uniforms:{uvTransform:{value:new _e},t2D:{value:null},backgroundIntensity:{value:1}},vertexShader:ve.background_vert,fragmentShader:ve.background_frag},backgroundCube:{uniforms:{envMap:{value:null},flipEnvMap:{value:-1},backgroundBlurriness:{value:0},backgroundIntensity:{value:1},backgroundRotation:{value:new _e}},vertexShader:ve.backgroundCube_vert,fragmentShader:ve.backgroundCube_frag},cube:{uniforms:{tCube:{value:null},tFlip:{value:-1},opacity:{value:1}},vertexShader:ve.cube_vert,fragmentShader:ve.cube_frag},equirect:{uniforms:{tEquirect:{value:null}},vertexShader:ve.equirect_vert,fragmentShader:ve.equirect_frag},distanceRGBA:{uniforms:bn([Vt.common,Vt.displacementmap,{referencePosition:{value:new K},nearDistance:{value:1},farDistance:{value:1e3}}]),vertexShader:ve.distanceRGBA_vert,fragmentShader:ve.distanceRGBA_frag},shadow:{uniforms:bn([Vt.lights,Vt.fog,{color:{value:new qt(0)},opacity:{value:1}}]),vertexShader:ve.shadow_vert,fragmentShader:ve.shadow_frag}};Yi.physical={uniforms:bn([Yi.standard.uniforms,{clearcoat:{value:0},clearcoatMap:{value:null},clearcoatMapTransform:{value:new _e},clearcoatNormalMap:{value:null},clearcoatNormalMapTransform:{value:new _e},clearcoatNormalScale:{value:new me(1,1)},clearcoatRoughness:{value:0},clearcoatRoughnessMap:{value:null},clearcoatRoughnessMapTransform:{value:new _e},dispersion:{value:0},iridescence:{value:0},iridescenceMap:{value:null},iridescenceMapTransform:{value:new _e},iridescenceIOR:{value:1.3},iridescenceThicknessMinimum:{value:100},iridescenceThicknessMaximum:{value:400},iridescenceThicknessMap:{value:null},iridescenceThicknessMapTransform:{value:new _e},sheen:{value:0},sheenColor:{value:new qt(0)},sheenColorMap:{value:null},sheenColorMapTransform:{value:new _e},sheenRoughness:{value:1},sheenRoughnessMap:{value:null},sheenRoughnessMapTransform:{value:new _e},transmission:{value:0},transmissionMap:{value:null},transmissionMapTransform:{value:new _e},transmissionSamplerSize:{value:new me},transmissionSamplerMap:{value:null},thickness:{value:0},thicknessMap:{value:null},thicknessMapTransform:{value:new _e},attenuationDistance:{value:0},attenuationColor:{value:new qt(0)},specularColor:{value:new qt(1,1,1)},specularColorMap:{value:null},specularColorMapTransform:{value:new _e},specularIntensity:{value:1},specularIntensityMap:{value:null},specularIntensityMapTransform:{value:new _e},anisotropyVector:{value:new me},anisotropyMap:{value:null},anisotropyMapTransform:{value:new _e}}]),vertexShader:ve.meshphysical_vert,fragmentShader:ve.meshphysical_frag};var mh={r:0,b:0,g:0},ps=new Cn,UM=new Le;function NM(i,t,e,n,r,s,a){let l=new qt(0),u=s===!0?0:1,h,d,f=null,p=0,g=null;function x(E){let S=E.isScene===!0?E.background:null;return S&&S.isTexture&&(S=(E.backgroundBlurriness>0?e:t).get(S)),S}function b(E){let S=!1,A=x(E);A===null?_(l,u):A&&A.isColor&&(_(A,1),S=!0);let C=i.xr.getEnvironmentBlendMode();C==="additive"?n.buffers.color.setClear(0,0,0,1,a):C==="alpha-blend"&&n.buffers.color.setClear(0,0,0,0,a),(i.autoClear||S)&&(n.buffers.depth.setTest(!0),n.buffers.depth.setMask(!0),n.buffers.color.setMask(!0),i.clear(i.autoClearColor,i.autoClearDepth,i.autoClearStencil))}function y(E,S){let A=x(S);A&&(A.isCubeTexture||A.mapping===ba)?(d===void 0&&(d=new Ie(new Ar(1,1,1),new Ti({name:"BackgroundCubeMaterial",uniforms:ds(Yi.backgroundCube.uniforms),vertexShader:Yi.backgroundCube.vertexShader,fragmentShader:Yi.backgroundCube.fragmentShader,side:fn,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),d.geometry.deleteAttribute("normal"),d.geometry.deleteAttribute("uv"),d.onBeforeRender=function(C,L,I){this.matrixWorld.copyPosition(I.matrixWorld)},Object.defineProperty(d.material,"envMap",{get:function(){return this.uniforms.envMap.value}}),r.update(d)),ps.copy(S.backgroundRotation),ps.x*=-1,ps.y*=-1,ps.z*=-1,A.isCubeTexture&&A.isRenderTargetTexture===!1&&(ps.y*=-1,ps.z*=-1),d.material.uniforms.envMap.value=A,d.material.uniforms.flipEnvMap.value=A.isCubeTexture&&A.isRenderTargetTexture===!1?-1:1,d.material.uniforms.backgroundBlurriness.value=S.backgroundBlurriness,d.material.uniforms.backgroundIntensity.value=S.backgroundIntensity,d.material.uniforms.backgroundRotation.value.setFromMatrix4(UM.makeRotationFromEuler(ps)),d.material.toneMapped=Ae.getTransfer(A.colorSpace)!==Fe,(f!==A||p!==A.version||g!==i.toneMapping)&&(d.material.needsUpdate=!0,f=A,p=A.version,g=i.toneMapping),d.layers.enableAll(),E.unshift(d,d.geometry,d.material,0,0,null)):A&&A.isTexture&&(h===void 0&&(h=new Ie(new Ai(2,2),new Ti({name:"BackgroundMaterial",uniforms:ds(Yi.background.uniforms),vertexShader:Yi.background.vertexShader,fragmentShader:Yi.background.fragmentShader,side:Mi,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),h.geometry.deleteAttribute("normal"),Object.defineProperty(h.material,"map",{get:function(){return this.uniforms.t2D.value}}),r.update(h)),h.material.uniforms.t2D.value=A,h.material.uniforms.backgroundIntensity.value=S.backgroundIntensity,h.material.toneMapped=Ae.getTransfer(A.colorSpace)!==Fe,A.matrixAutoUpdate===!0&&A.updateMatrix(),h.material.uniforms.uvTransform.value.copy(A.matrix),(f!==A||p!==A.version||g!==i.toneMapping)&&(h.material.needsUpdate=!0,f=A,p=A.version,g=i.toneMapping),h.layers.enableAll(),E.unshift(h,h.geometry,h.material,0,0,null))}function _(E,S){E.getRGB(mh,Cf(i)),n.buffers.color.setClear(mh.r,mh.g,mh.b,S,a)}function w(){d!==void 0&&(d.geometry.dispose(),d.material.dispose(),d=void 0),h!==void 0&&(h.geometry.dispose(),h.material.dispose(),h=void 0)}return{getClearColor:function(){return l},setClearColor:function(E,S=1){l.set(E),u=S,_(l,u)},getClearAlpha:function(){return u},setClearAlpha:function(E){u=E,_(l,u)},render:b,addToRenderList:y,dispose:w}}function OM(i,t){let e=i.getParameter(i.MAX_VERTEX_ATTRIBS),n={},r=p(null),s=r,a=!1;function l(P,B,U,G,W){let $=!1,q=f(G,U,B);s!==q&&(s=q,h(s.object)),$=g(P,G,U,W),$&&x(P,G,U,W),W!==null&&t.update(W,i.ELEMENT_ARRAY_BUFFER),($||a)&&(a=!1,S(P,B,U,G),W!==null&&i.bindBuffer(i.ELEMENT_ARRAY_BUFFER,t.get(W).buffer))}function u(){return i.createVertexArray()}function h(P){return i.bindVertexArray(P)}function d(P){return i.deleteVertexArray(P)}function f(P,B,U){let G=U.wireframe===!0,W=n[P.id];W===void 0&&(W={},n[P.id]=W);let $=W[B.id];$===void 0&&($={},W[B.id]=$);let q=$[G];return q===void 0&&(q=p(u()),$[G]=q),q}function p(P){let B=[],U=[],G=[];for(let W=0;W<e;W++)B[W]=0,U[W]=0,G[W]=0;return{geometry:null,program:null,wireframe:!1,newAttributes:B,enabledAttributes:U,attributeDivisors:G,object:P,attributes:{},index:null}}function g(P,B,U,G){let W=s.attributes,$=B.attributes,q=0,Y=U.getAttributes();for(let X in Y)if(Y[X].location>=0){let et=W[X],yt=$[X];if(yt===void 0&&(X==="instanceMatrix"&&P.instanceMatrix&&(yt=P.instanceMatrix),X==="instanceColor"&&P.instanceColor&&(yt=P.instanceColor)),et===void 0||et.attribute!==yt||yt&&et.data!==yt.data)return!0;q++}return s.attributesNum!==q||s.index!==G}function x(P,B,U,G){let W={},$=B.attributes,q=0,Y=U.getAttributes();for(let X in Y)if(Y[X].location>=0){let et=$[X];et===void 0&&(X==="instanceMatrix"&&P.instanceMatrix&&(et=P.instanceMatrix),X==="instanceColor"&&P.instanceColor&&(et=P.instanceColor));let yt={};yt.attribute=et,et&&et.data&&(yt.data=et.data),W[X]=yt,q++}s.attributes=W,s.attributesNum=q,s.index=G}function b(){let P=s.newAttributes;for(let B=0,U=P.length;B<U;B++)P[B]=0}function y(P){_(P,0)}function _(P,B){let U=s.newAttributes,G=s.enabledAttributes,W=s.attributeDivisors;U[P]=1,G[P]===0&&(i.enableVertexAttribArray(P),G[P]=1),W[P]!==B&&(i.vertexAttribDivisor(P,B),W[P]=B)}function w(){let P=s.newAttributes,B=s.enabledAttributes;for(let U=0,G=B.length;U<G;U++)B[U]!==P[U]&&(i.disableVertexAttribArray(U),B[U]=0)}function E(P,B,U,G,W,$,q){q===!0?i.vertexAttribIPointer(P,B,U,W,$):i.vertexAttribPointer(P,B,U,G,W,$)}function S(P,B,U,G){b();let W=G.attributes,$=U.getAttributes(),q=B.defaultAttributeValues;for(let Y in $){let X=$[Y];if(X.location>=0){let j=W[Y];if(j===void 0&&(Y==="instanceMatrix"&&P.instanceMatrix&&(j=P.instanceMatrix),Y==="instanceColor"&&P.instanceColor&&(j=P.instanceColor)),j!==void 0){let et=j.normalized,yt=j.itemSize,Ut=t.get(j);if(Ut===void 0)continue;let pt=Ut.buffer,It=Ut.type,Ot=Ut.bytesPerElement,it=It===i.INT||It===i.UNSIGNED_INT||j.gpuType===Fl;if(j.isInterleavedBufferAttribute){let ot=j.data,ft=ot.stride,kt=j.offset;if(ot.isInstancedInterleavedBuffer){for(let Mt=0;Mt<X.locationSize;Mt++)_(X.location+Mt,ot.meshPerAttribute);P.isInstancedMesh!==!0&&G._maxInstanceCount===void 0&&(G._maxInstanceCount=ot.meshPerAttribute*ot.count)}else for(let Mt=0;Mt<X.locationSize;Mt++)y(X.location+Mt);i.bindBuffer(i.ARRAY_BUFFER,pt);for(let Mt=0;Mt<X.locationSize;Mt++)E(X.location+Mt,yt/X.locationSize,It,et,ft*Ot,(kt+yt/X.locationSize*Mt)*Ot,it)}else{if(j.isInstancedBufferAttribute){for(let ot=0;ot<X.locationSize;ot++)_(X.location+ot,j.meshPerAttribute);P.isInstancedMesh!==!0&&G._maxInstanceCount===void 0&&(G._maxInstanceCount=j.meshPerAttribute*j.count)}else for(let ot=0;ot<X.locationSize;ot++)y(X.location+ot);i.bindBuffer(i.ARRAY_BUFFER,pt);for(let ot=0;ot<X.locationSize;ot++)E(X.location+ot,yt/X.locationSize,It,et,yt*Ot,yt/X.locationSize*ot*Ot,it)}}else if(q!==void 0){let et=q[Y];if(et!==void 0)switch(et.length){case 2:i.vertexAttrib2fv(X.location,et);break;case 3:i.vertexAttrib3fv(X.location,et);break;case 4:i.vertexAttrib4fv(X.location,et);break;default:i.vertexAttrib1fv(X.location,et)}}}}w()}function A(){I();for(let P in n){let B=n[P];for(let U in B){let G=B[U];for(let W in G)d(G[W].object),delete G[W];delete B[U]}delete n[P]}}function C(P){if(n[P.id]===void 0)return;let B=n[P.id];for(let U in B){let G=B[U];for(let W in G)d(G[W].object),delete G[W];delete B[U]}delete n[P.id]}function L(P){for(let B in n){let U=n[B];if(U[P.id]===void 0)continue;let G=U[P.id];for(let W in G)d(G[W].object),delete G[W];delete U[P.id]}}function I(){R(),a=!0,s!==r&&(s=r,h(s.object))}function R(){r.geometry=null,r.program=null,r.wireframe=!1}return{setup:l,reset:I,resetDefaultState:R,dispose:A,releaseStatesOfGeometry:C,releaseStatesOfProgram:L,initAttributes:b,enableAttribute:y,disableUnusedAttributes:w}}function kM(i,t,e){let n;function r(h){n=h}function s(h,d){i.drawArrays(n,h,d),e.update(d,n,1)}function a(h,d,f){f!==0&&(i.drawArraysInstanced(n,h,d,f),e.update(d,n,f))}function l(h,d,f){if(f===0)return;t.get("WEBGL_multi_draw").multiDrawArraysWEBGL(n,h,0,d,0,f);let g=0;for(let x=0;x<f;x++)g+=d[x];e.update(g,n,1)}function u(h,d,f,p){if(f===0)return;let g=t.get("WEBGL_multi_draw");if(g===null)for(let x=0;x<h.length;x++)a(h[x],d[x],p[x]);else{g.multiDrawArraysInstancedWEBGL(n,h,0,d,0,p,0,f);let x=0;for(let b=0;b<f;b++)x+=d[b]*p[b];e.update(x,n,1)}}this.setMode=r,this.render=s,this.renderInstances=a,this.renderMultiDraw=l,this.renderMultiDrawInstances=u}function BM(i,t,e,n){let r;function s(){if(r!==void 0)return r;if(t.has("EXT_texture_filter_anisotropic")===!0){let L=t.get("EXT_texture_filter_anisotropic");r=i.getParameter(L.MAX_TEXTURE_MAX_ANISOTROPY_EXT)}else r=0;return r}function a(L){return!(L!==xn&&n.convert(L)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_FORMAT))}function l(L){let I=L===ro&&(t.has("EXT_color_buffer_half_float")||t.has("EXT_color_buffer_float"));return!(L!==Ci&&n.convert(L)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_TYPE)&&L!==Ri&&!I)}function u(L){if(L==="highp"){if(i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.HIGH_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.HIGH_FLOAT).precision>0)return"highp";L="mediump"}return L==="mediump"&&i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.MEDIUM_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.MEDIUM_FLOAT).precision>0?"mediump":"lowp"}let h=e.precision!==void 0?e.precision:"highp",d=u(h);d!==h&&(console.warn("THREE.WebGLRenderer:",h,"not supported, using",d,"instead."),h=d);let f=e.logarithmicDepthBuffer===!0,p=e.reversedDepthBuffer===!0&&t.has("EXT_clip_control"),g=i.getParameter(i.MAX_TEXTURE_IMAGE_UNITS),x=i.getParameter(i.MAX_VERTEX_TEXTURE_IMAGE_UNITS),b=i.getParameter(i.MAX_TEXTURE_SIZE),y=i.getParameter(i.MAX_CUBE_MAP_TEXTURE_SIZE),_=i.getParameter(i.MAX_VERTEX_ATTRIBS),w=i.getParameter(i.MAX_VERTEX_UNIFORM_VECTORS),E=i.getParameter(i.MAX_VARYING_VECTORS),S=i.getParameter(i.MAX_FRAGMENT_UNIFORM_VECTORS),A=x>0,C=i.getParameter(i.MAX_SAMPLES);return{isWebGL2:!0,getMaxAnisotropy:s,getMaxPrecision:u,textureFormatReadable:a,textureTypeReadable:l,precision:h,logarithmicDepthBuffer:f,reversedDepthBuffer:p,maxTextures:g,maxVertexTextures:x,maxTextureSize:b,maxCubemapSize:y,maxAttributes:_,maxVertexUniforms:w,maxVaryings:E,maxFragmentUniforms:S,vertexTextures:A,maxSamples:C}}function zM(i){let t=this,e=null,n=0,r=!1,s=!1,a=new Gi,l=new _e,u={value:null,needsUpdate:!1};this.uniform=u,this.numPlanes=0,this.numIntersection=0,this.init=function(f,p){let g=f.length!==0||p||n!==0||r;return r=p,n=f.length,g},this.beginShadows=function(){s=!0,d(null)},this.endShadows=function(){s=!1},this.setGlobalState=function(f,p){e=d(f,p,0)},this.setState=function(f,p,g){let x=f.clippingPlanes,b=f.clipIntersection,y=f.clipShadows,_=i.get(f);if(!r||x===null||x.length===0||s&&!y)s?d(null):h();else{let w=s?0:n,E=w*4,S=_.clippingState||null;u.value=S,S=d(x,p,E,g);for(let A=0;A!==E;++A)S[A]=e[A];_.clippingState=S,this.numIntersection=b?this.numPlanes:0,this.numPlanes+=w}};function h(){u.value!==e&&(u.value=e,u.needsUpdate=n>0),t.numPlanes=n,t.numIntersection=0}function d(f,p,g,x){let b=f!==null?f.length:0,y=null;if(b!==0){if(y=u.value,x!==!0||y===null){let _=g+b*4,w=p.matrixWorldInverse;l.getNormalMatrix(w),(y===null||y.length<_)&&(y=new Float32Array(_));for(let E=0,S=g;E!==b;++E,S+=4)a.copy(f[E]).applyMatrix4(w,l),a.normal.toArray(y,S),y[S+3]=a.constant}u.value=y,u.needsUpdate=!0}return t.numPlanes=b,t.numIntersection=0,y}}function VM(i){let t=new WeakMap;function e(a,l){return l===Pl?a.mapping=us:l===Il&&(a.mapping=fs),a}function n(a){if(a&&a.isTexture){let l=a.mapping;if(l===Pl||l===Il)if(t.has(a)){let u=t.get(a).texture;return e(u,a.mapping)}else{let u=a.image;if(u&&u.height>0){let h=new il(u.height);return h.fromEquirectangularTexture(i,a),t.set(a,h),a.addEventListener("dispose",r),e(h.texture,a.mapping)}else return null}}return a}function r(a){let l=a.target;l.removeEventListener("dispose",r);let u=t.get(l);u!==void 0&&(t.delete(l),u.dispose())}function s(){t=new WeakMap}return{get:n,dispose:s}}var co=4,lg=[.125,.215,.35,.446,.526,.582],_s=20,Df=new ya,hg=new qt,Ff=null,Lf=0,Uf=0,Nf=!1,gs=(1+Math.sqrt(5))/2,ao=1/gs,ug=[new K(-gs,ao,0),new K(gs,ao,0),new K(-ao,0,gs),new K(ao,0,gs),new K(0,gs,-ao),new K(0,gs,ao),new K(-1,1,-1),new K(1,1,-1),new K(-1,1,1),new K(1,1,1)],HM=new K,vh=class{constructor(t){this._renderer=t,this._pingPongRenderTarget=null,this._lodMax=0,this._cubeSize=0,this._lodPlanes=[],this._sizeLods=[],this._sigmas=[],this._blurMaterial=null,this._cubemapMaterial=null,this._equirectMaterial=null,this._compileMaterial(this._blurMaterial)}fromScene(t,e=0,n=.1,r=100,s={}){let{size:a=256,position:l=HM}=s;Ff=this._renderer.getRenderTarget(),Lf=this._renderer.getActiveCubeFace(),Uf=this._renderer.getActiveMipmapLevel(),Nf=this._renderer.xr.enabled,this._renderer.xr.enabled=!1,this._setSize(a);let u=this._allocateTargets();return u.depthBuffer=!0,this._sceneToCubeUV(t,n,r,u,l),e>0&&this._blur(u,0,0,e),this._applyPMREM(u),this._cleanup(u),u}fromEquirectangular(t,e=null){return this._fromTexture(t,e)}fromCubemap(t,e=null){return this._fromTexture(t,e)}compileCubemapShader(){this._cubemapMaterial===null&&(this._cubemapMaterial=pg(),this._compileMaterial(this._cubemapMaterial))}compileEquirectangularShader(){this._equirectMaterial===null&&(this._equirectMaterial=dg(),this._compileMaterial(this._equirectMaterial))}dispose(){this._dispose(),this._cubemapMaterial!==null&&this._cubemapMaterial.dispose(),this._equirectMaterial!==null&&this._equirectMaterial.dispose()}_setSize(t){this._lodMax=Math.floor(Math.log2(t)),this._cubeSize=Math.pow(2,this._lodMax)}_dispose(){this._blurMaterial!==null&&this._blurMaterial.dispose(),this._pingPongRenderTarget!==null&&this._pingPongRenderTarget.dispose();for(let t=0;t<this._lodPlanes.length;t++)this._lodPlanes[t].dispose()}_cleanup(t){this._renderer.setRenderTarget(Ff,Lf,Uf),this._renderer.xr.enabled=Nf,t.scissorTest=!1,gh(t,0,0,t.width,t.height)}_fromTexture(t,e){t.mapping===us||t.mapping===fs?this._setSize(t.image.length===0?16:t.image[0].width||t.image[0].image.width):this._setSize(t.image.width/4),Ff=this._renderer.getRenderTarget(),Lf=this._renderer.getActiveCubeFace(),Uf=this._renderer.getActiveMipmapLevel(),Nf=this._renderer.xr.enabled,this._renderer.xr.enabled=!1;let n=e||this._allocateTargets();return this._textureToCubeUV(t,n),this._applyPMREM(n),this._cleanup(n),n}_allocateTargets(){let t=3*Math.max(this._cubeSize,112),e=4*this._cubeSize,n={magFilter:Tn,minFilter:Tn,generateMipmaps:!1,type:ro,format:xn,colorSpace:cs,depthBuffer:!1},r=fg(t,e,n);if(this._pingPongRenderTarget===null||this._pingPongRenderTarget.width!==t||this._pingPongRenderTarget.height!==e){this._pingPongRenderTarget!==null&&this._dispose(),this._pingPongRenderTarget=fg(t,e,n);let{_lodMax:s}=this;({sizeLods:this._sizeLods,lodPlanes:this._lodPlanes,sigmas:this._sigmas}=GM(s)),this._blurMaterial=WM(s,t,e)}return r}_compileMaterial(t){let e=new Ie(this._lodPlanes[0],t);this._renderer.compile(e,Df)}_sceneToCubeUV(t,e,n,r,s){let u=new En(90,1,e,n),h=[1,-1,1,1,1,1],d=[1,1,1,-1,-1,-1],f=this._renderer,p=f.autoClear,g=f.toneMapping;f.getClearColor(hg),f.toneMapping=hr,f.autoClear=!1,f.state.buffers.depth.getReversed()&&(f.setRenderTarget(r),f.clearDepth(),f.setRenderTarget(null));let b=new Ei({name:"PMREM.Background",side:fn,depthWrite:!1,depthTest:!1}),y=new Ie(new Ar,b),_=!1,w=t.background;w?w.isColor&&(b.color.copy(w),t.background=null,_=!0):(b.color.copy(hg),_=!0);for(let E=0;E<6;E++){let S=E%3;S===0?(u.up.set(0,h[E],0),u.position.set(s.x,s.y,s.z),u.lookAt(s.x+d[E],s.y,s.z)):S===1?(u.up.set(0,0,h[E]),u.position.set(s.x,s.y,s.z),u.lookAt(s.x,s.y+d[E],s.z)):(u.up.set(0,h[E],0),u.position.set(s.x,s.y,s.z),u.lookAt(s.x,s.y,s.z+d[E]));let A=this._cubeSize;gh(r,S*A,E>2?A:0,A,A),f.setRenderTarget(r),_&&f.render(y,u),f.render(t,u)}y.geometry.dispose(),y.material.dispose(),f.toneMapping=g,f.autoClear=p,t.background=w}_textureToCubeUV(t,e){let n=this._renderer,r=t.mapping===us||t.mapping===fs;r?(this._cubemapMaterial===null&&(this._cubemapMaterial=pg()),this._cubemapMaterial.uniforms.flipEnvMap.value=t.isRenderTargetTexture===!1?-1:1):this._equirectMaterial===null&&(this._equirectMaterial=dg());let s=r?this._cubemapMaterial:this._equirectMaterial,a=new Ie(this._lodPlanes[0],s),l=s.uniforms;l.envMap.value=t;let u=this._cubeSize;gh(e,0,0,3*u,2*u),n.setRenderTarget(e),n.render(a,Df)}_applyPMREM(t){let e=this._renderer,n=e.autoClear;e.autoClear=!1;let r=this._lodPlanes.length;for(let s=1;s<r;s++){let a=Math.sqrt(this._sigmas[s]*this._sigmas[s]-this._sigmas[s-1]*this._sigmas[s-1]),l=ug[(r-s-1)%ug.length];this._blur(t,s-1,s,a,l)}e.autoClear=n}_blur(t,e,n,r,s){let a=this._pingPongRenderTarget;this._halfBlur(t,a,e,n,r,"latitudinal",s),this._halfBlur(a,t,n,n,r,"longitudinal",s)}_halfBlur(t,e,n,r,s,a,l){let u=this._renderer,h=this._blurMaterial;a!=="latitudinal"&&a!=="longitudinal"&&console.error("blur direction must be either latitudinal or longitudinal!");let d=3,f=new Ie(this._lodPlanes[r],h),p=h.uniforms,g=this._sizeLods[n]-1,x=isFinite(s)?Math.PI/(2*g):2*Math.PI/(2*_s-1),b=s/x,y=isFinite(s)?1+Math.floor(d*b):_s;y>_s&&console.warn(`sigmaRadians, ${s}, is too large and will clip, as it requested ${y} samples when the maximum is set to ${_s}`);let _=[],w=0;for(let L=0;L<_s;++L){let I=L/b,R=Math.exp(-I*I/2);_.push(R),L===0?w+=R:L<y&&(w+=2*R)}for(let L=0;L<_.length;L++)_[L]=_[L]/w;p.envMap.value=t.texture,p.samples.value=y,p.weights.value=_,p.latitudinal.value=a==="latitudinal",l&&(p.poleAxis.value=l);let{_lodMax:E}=this;p.dTheta.value=x,p.mipInt.value=E-n;let S=this._sizeLods[r],A=3*S*(r>E-co?r-E+co:0),C=4*(this._cubeSize-S);gh(e,A,C,3*S,2*S),u.setRenderTarget(e),u.render(f,Df)}};function GM(i){let t=[],e=[],n=[],r=i,s=i-co+1+lg.length;for(let a=0;a<s;a++){let l=Math.pow(2,r);e.push(l);let u=1/l;a>i-co?u=lg[a-i+co-1]:a===0&&(u=0),n.push(u);let h=1/(l-2),d=-h,f=1+h,p=[d,d,f,d,f,f,d,d,f,f,d,f],g=6,x=6,b=3,y=2,_=1,w=new Float32Array(b*x*g),E=new Float32Array(y*x*g),S=new Float32Array(_*x*g);for(let C=0;C<g;C++){let L=C%3*2/3-1,I=C>2?0:-1,R=[L,I,0,L+2/3,I,0,L+2/3,I+1,0,L,I,0,L+2/3,I+1,0,L,I+1,0];w.set(R,b*x*C),E.set(p,y*x*C);let P=[C,C,C,C,C,C];S.set(P,_*x*C)}let A=new Ue;A.setAttribute("position",new en(w,b)),A.setAttribute("uv",new en(E,y)),A.setAttribute("faceIndex",new en(S,_)),t.push(A),r>co&&r--}return{lodPlanes:t,sizeLods:e,sigmas:n}}function fg(i,t,e){let n=new Wi(i,t,e);return n.texture.mapping=ba,n.texture.name="PMREM.cubeUv",n.scissorTest=!0,n}function gh(i,t,e,n,r){i.viewport.set(t,e,n,r),i.scissor.set(t,e,n,r)}function WM(i,t,e){let n=new Float32Array(_s),r=new K(0,1,0);return new Ti({name:"SphericalGaussianBlur",defines:{n:_s,CUBEUV_TEXEL_WIDTH:1/t,CUBEUV_TEXEL_HEIGHT:1/e,CUBEUV_MAX_MIP:`${i}.0`},uniforms:{envMap:{value:null},samples:{value:1},weights:{value:n},latitudinal:{value:!1},dTheta:{value:0},mipInt:{value:0},poleAxis:{value:r}},vertexShader:qf(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			varying vec3 vOutputDirection;

			uniform sampler2D envMap;
			uniform int samples;
			uniform float weights[ n ];
			uniform bool latitudinal;
			uniform float dTheta;
			uniform float mipInt;
			uniform vec3 poleAxis;

			#define ENVMAP_TYPE_CUBE_UV
			#include <cube_uv_reflection_fragment>

			vec3 getSample( float theta, vec3 axis ) {

				float cosTheta = cos( theta );
				// Rodrigues' axis-angle rotation
				vec3 sampleDirection = vOutputDirection * cosTheta
					+ cross( axis, vOutputDirection ) * sin( theta )
					+ axis * dot( axis, vOutputDirection ) * ( 1.0 - cosTheta );

				return bilinearCubeUV( envMap, sampleDirection, mipInt );

			}

			void main() {

				vec3 axis = latitudinal ? poleAxis : cross( poleAxis, vOutputDirection );

				if ( all( equal( axis, vec3( 0.0 ) ) ) ) {

					axis = vec3( vOutputDirection.z, 0.0, - vOutputDirection.x );

				}

				axis = normalize( axis );

				gl_FragColor = vec4( 0.0, 0.0, 0.0, 1.0 );
				gl_FragColor.rgb += weights[ 0 ] * getSample( 0.0, axis );

				for ( int i = 1; i < n; i++ ) {

					if ( i >= samples ) {

						break;

					}

					float theta = dTheta * float( i );
					gl_FragColor.rgb += weights[ i ] * getSample( -1.0 * theta, axis );
					gl_FragColor.rgb += weights[ i ] * getSample( theta, axis );

				}

			}
		`,blending:lr,depthTest:!1,depthWrite:!1})}function dg(){return new Ti({name:"EquirectangularToCubeUV",uniforms:{envMap:{value:null}},vertexShader:qf(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			varying vec3 vOutputDirection;

			uniform sampler2D envMap;

			#include <common>

			void main() {

				vec3 outputDirection = normalize( vOutputDirection );
				vec2 uv = equirectUv( outputDirection );

				gl_FragColor = vec4( texture2D ( envMap, uv ).rgb, 1.0 );

			}
		`,blending:lr,depthTest:!1,depthWrite:!1})}function pg(){return new Ti({name:"CubemapToCubeUV",uniforms:{envMap:{value:null},flipEnvMap:{value:-1}},vertexShader:qf(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			uniform float flipEnvMap;

			varying vec3 vOutputDirection;

			uniform samplerCube envMap;

			void main() {

				gl_FragColor = textureCube( envMap, vec3( flipEnvMap * vOutputDirection.x, vOutputDirection.yz ) );

			}
		`,blending:lr,depthTest:!1,depthWrite:!1})}function qf(){return`

		precision mediump float;
		precision mediump int;

		attribute float faceIndex;

		varying vec3 vOutputDirection;

		// RH coordinate system; PMREM face-indexing convention
		vec3 getDirection( vec2 uv, float face ) {

			uv = 2.0 * uv - 1.0;

			vec3 direction = vec3( uv, 1.0 );

			if ( face == 0.0 ) {

				direction = direction.zyx; // ( 1, v, u ) pos x

			} else if ( face == 1.0 ) {

				direction = direction.xzy;
				direction.xz *= -1.0; // ( -u, 1, -v ) pos y

			} else if ( face == 2.0 ) {

				direction.x *= -1.0; // ( -u, v, 1 ) pos z

			} else if ( face == 3.0 ) {

				direction = direction.zyx;
				direction.xz *= -1.0; // ( -1, v, -u ) neg x

			} else if ( face == 4.0 ) {

				direction = direction.xzy;
				direction.xy *= -1.0; // ( -u, -1, v ) neg y

			} else if ( face == 5.0 ) {

				direction.z *= -1.0; // ( u, v, -1 ) neg z

			}

			return direction;

		}

		void main() {

			vOutputDirection = getDirection( uv, faceIndex );
			gl_Position = vec4( position, 1.0 );

		}
	`}function XM(i){let t=new WeakMap,e=null;function n(l){if(l&&l.isTexture){let u=l.mapping,h=u===Pl||u===Il,d=u===us||u===fs;if(h||d){let f=t.get(l),p=f!==void 0?f.texture.pmremVersion:0;if(l.isRenderTargetTexture&&l.pmremVersion!==p)return e===null&&(e=new vh(i)),f=h?e.fromEquirectangular(l,f):e.fromCubemap(l,f),f.texture.pmremVersion=l.pmremVersion,t.set(l,f),f.texture;if(f!==void 0)return f.texture;{let g=l.image;return h&&g&&g.height>0||d&&g&&r(g)?(e===null&&(e=new vh(i)),f=h?e.fromEquirectangular(l):e.fromCubemap(l),f.texture.pmremVersion=l.pmremVersion,t.set(l,f),l.addEventListener("dispose",s),f.texture):null}}}return l}function r(l){let u=0,h=6;for(let d=0;d<h;d++)l[d]!==void 0&&u++;return u===h}function s(l){let u=l.target;u.removeEventListener("dispose",s);let h=t.get(u);h!==void 0&&(t.delete(u),h.dispose())}function a(){t=new WeakMap,e!==null&&(e.dispose(),e=null)}return{get:n,dispose:a}}function qM(i){let t={};function e(n){if(t[n]!==void 0)return t[n];let r;switch(n){case"WEBGL_depth_texture":r=i.getExtension("WEBGL_depth_texture")||i.getExtension("MOZ_WEBGL_depth_texture")||i.getExtension("WEBKIT_WEBGL_depth_texture");break;case"EXT_texture_filter_anisotropic":r=i.getExtension("EXT_texture_filter_anisotropic")||i.getExtension("MOZ_EXT_texture_filter_anisotropic")||i.getExtension("WEBKIT_EXT_texture_filter_anisotropic");break;case"WEBGL_compressed_texture_s3tc":r=i.getExtension("WEBGL_compressed_texture_s3tc")||i.getExtension("MOZ_WEBGL_compressed_texture_s3tc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_s3tc");break;case"WEBGL_compressed_texture_pvrtc":r=i.getExtension("WEBGL_compressed_texture_pvrtc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_pvrtc");break;default:r=i.getExtension(n)}return t[n]=r,r}return{has:function(n){return e(n)!==null},init:function(){e("EXT_color_buffer_float"),e("WEBGL_clip_cull_distance"),e("OES_texture_float_linear"),e("EXT_color_buffer_half_float"),e("WEBGL_multisampled_render_to_texture"),e("WEBGL_render_shared_exponent")},get:function(n){let r=e(n);return r===null&&Js("THREE.WebGLRenderer: "+n+" extension not supported."),r}}}function $M(i,t,e,n){let r={},s=new WeakMap;function a(f){let p=f.target;p.index!==null&&t.remove(p.index);for(let x in p.attributes)t.remove(p.attributes[x]);p.removeEventListener("dispose",a),delete r[p.id];let g=s.get(p);g&&(t.remove(g),s.delete(p)),n.releaseStatesOfGeometry(p),p.isInstancedBufferGeometry===!0&&delete p._maxInstanceCount,e.memory.geometries--}function l(f,p){return r[p.id]===!0||(p.addEventListener("dispose",a),r[p.id]=!0,e.memory.geometries++),p}function u(f){let p=f.attributes;for(let g in p)t.update(p[g],i.ARRAY_BUFFER)}function h(f){let p=[],g=f.index,x=f.attributes.position,b=0;if(g!==null){let w=g.array;b=g.version;for(let E=0,S=w.length;E<S;E+=3){let A=w[E+0],C=w[E+1],L=w[E+2];p.push(A,C,C,L,L,A)}}else if(x!==void 0){let w=x.array;b=x.version;for(let E=0,S=w.length/3-1;E<S;E+=3){let A=E+0,C=E+1,L=E+2;p.push(A,C,C,L,L,A)}}else return;let y=new(Af(p)?na:ea)(p,1);y.version=b;let _=s.get(f);_&&t.remove(_),s.set(f,y)}function d(f){let p=s.get(f);if(p){let g=f.index;g!==null&&p.version<g.version&&h(f)}else h(f);return s.get(f)}return{get:l,update:u,getWireframeAttribute:d}}function YM(i,t,e){let n;function r(p){n=p}let s,a;function l(p){s=p.type,a=p.bytesPerElement}function u(p,g){i.drawElements(n,g,s,p*a),e.update(g,n,1)}function h(p,g,x){x!==0&&(i.drawElementsInstanced(n,g,s,p*a,x),e.update(g,n,x))}function d(p,g,x){if(x===0)return;t.get("WEBGL_multi_draw").multiDrawElementsWEBGL(n,g,0,s,p,0,x);let y=0;for(let _=0;_<x;_++)y+=g[_];e.update(y,n,1)}function f(p,g,x,b){if(x===0)return;let y=t.get("WEBGL_multi_draw");if(y===null)for(let _=0;_<p.length;_++)h(p[_]/a,g[_],b[_]);else{y.multiDrawElementsInstancedWEBGL(n,g,0,s,p,0,b,0,x);let _=0;for(let w=0;w<x;w++)_+=g[w]*b[w];e.update(_,n,1)}}this.setMode=r,this.setIndex=l,this.render=u,this.renderInstances=h,this.renderMultiDraw=d,this.renderMultiDrawInstances=f}function jM(i){let t={geometries:0,textures:0},e={frame:0,calls:0,triangles:0,points:0,lines:0};function n(s,a,l){switch(e.calls++,a){case i.TRIANGLES:e.triangles+=l*(s/3);break;case i.LINES:e.lines+=l*(s/2);break;case i.LINE_STRIP:e.lines+=l*(s-1);break;case i.LINE_LOOP:e.lines+=l*s;break;case i.POINTS:e.points+=l*s;break;default:console.error("THREE.WebGLInfo: Unknown draw mode:",a);break}}function r(){e.calls=0,e.triangles=0,e.points=0,e.lines=0}return{memory:t,render:e,programs:null,autoReset:!0,reset:r,update:n}}function ZM(i,t,e){let n=new WeakMap,r=new De;function s(a,l,u){let h=a.morphTargetInfluences,d=l.morphAttributes.position||l.morphAttributes.normal||l.morphAttributes.color,f=d!==void 0?d.length:0,p=n.get(l);if(p===void 0||p.count!==f){let R=function(){L.dispose(),n.delete(l),l.removeEventListener("dispose",R)};p!==void 0&&p.texture.dispose();let g=l.morphAttributes.position!==void 0,x=l.morphAttributes.normal!==void 0,b=l.morphAttributes.color!==void 0,y=l.morphAttributes.position||[],_=l.morphAttributes.normal||[],w=l.morphAttributes.color||[],E=0;g===!0&&(E=1),x===!0&&(E=2),b===!0&&(E=3);let S=l.attributes.position.count*E,A=1;S>t.maxTextureSize&&(A=Math.ceil(S/t.maxTextureSize),S=t.maxTextureSize);let C=new Float32Array(S*A*4*f),L=new Qo(C,S,A,f);L.type=Ri,L.needsUpdate=!0;let I=E*4;for(let P=0;P<f;P++){let B=y[P],U=_[P],G=w[P],W=S*A*4*P;for(let $=0;$<B.count;$++){let q=$*I;g===!0&&(r.fromBufferAttribute(B,$),C[W+q+0]=r.x,C[W+q+1]=r.y,C[W+q+2]=r.z,C[W+q+3]=0),x===!0&&(r.fromBufferAttribute(U,$),C[W+q+4]=r.x,C[W+q+5]=r.y,C[W+q+6]=r.z,C[W+q+7]=0),b===!0&&(r.fromBufferAttribute(G,$),C[W+q+8]=r.x,C[W+q+9]=r.y,C[W+q+10]=r.z,C[W+q+11]=G.itemSize===4?r.w:1)}}p={count:f,texture:L,size:new me(S,A)},n.set(l,p),l.addEventListener("dispose",R)}if(a.isInstancedMesh===!0&&a.morphTexture!==null)u.getUniforms().setValue(i,"morphTexture",a.morphTexture,e);else{let g=0;for(let b=0;b<h.length;b++)g+=h[b];let x=l.morphTargetsRelative?1:1-g;u.getUniforms().setValue(i,"morphTargetBaseInfluence",x),u.getUniforms().setValue(i,"morphTargetInfluences",h)}u.getUniforms().setValue(i,"morphTargetsTexture",p.texture,e),u.getUniforms().setValue(i,"morphTargetsTextureSize",p.size)}return{update:s}}function JM(i,t,e,n){let r=new WeakMap;function s(u){let h=n.render.frame,d=u.geometry,f=t.get(u,d);if(r.get(f)!==h&&(t.update(f),r.set(f,h)),u.isInstancedMesh&&(u.hasEventListener("dispose",l)===!1&&u.addEventListener("dispose",l),r.get(u)!==h&&(e.update(u.instanceMatrix,i.ARRAY_BUFFER),u.instanceColor!==null&&e.update(u.instanceColor,i.ARRAY_BUFFER),r.set(u,h))),u.isSkinnedMesh){let p=u.skeleton;r.get(p)!==h&&(p.update(),r.set(p,h))}return f}function a(){r=new WeakMap}function l(u){let h=u.target;h.removeEventListener("dispose",l),e.remove(h.instanceMatrix),h.instanceColor!==null&&e.remove(h.instanceColor)}return{update:s,dispose:a}}var Lg=new An,mg=new ha(1,1),Ug=new Qo,Ng=new el,Og=new ra,gg=[],_g=[],vg=new Float32Array(16),yg=new Float32Array(9),xg=new Float32Array(4);function ho(i,t,e){let n=i[0];if(n<=0||n>0)return i;let r=t*e,s=gg[r];if(s===void 0&&(s=new Float32Array(r),gg[r]=s),t!==0){n.toArray(s,0);for(let a=1,l=0;a!==t;++a)l+=e,i[a].toArray(s,l)}return s}function je(i,t){if(i.length!==t.length)return!1;for(let e=0,n=i.length;e<n;e++)if(i[e]!==t[e])return!1;return!0}function Ze(i,t){for(let e=0,n=t.length;e<n;e++)i[e]=t[e]}function yh(i,t){let e=_g[t];e===void 0&&(e=new Int32Array(t),_g[t]=e);for(let n=0;n!==t;++n)e[n]=i.allocateTextureUnit();return e}function KM(i,t){let e=this.cache;e[0]!==t&&(i.uniform1f(this.addr,t),e[0]=t)}function QM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y)&&(i.uniform2f(this.addr,t.x,t.y),e[0]=t.x,e[1]=t.y);else{if(je(e,t))return;i.uniform2fv(this.addr,t),Ze(e,t)}}function tw(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z)&&(i.uniform3f(this.addr,t.x,t.y,t.z),e[0]=t.x,e[1]=t.y,e[2]=t.z);else if(t.r!==void 0)(e[0]!==t.r||e[1]!==t.g||e[2]!==t.b)&&(i.uniform3f(this.addr,t.r,t.g,t.b),e[0]=t.r,e[1]=t.g,e[2]=t.b);else{if(je(e,t))return;i.uniform3fv(this.addr,t),Ze(e,t)}}function ew(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z||e[3]!==t.w)&&(i.uniform4f(this.addr,t.x,t.y,t.z,t.w),e[0]=t.x,e[1]=t.y,e[2]=t.z,e[3]=t.w);else{if(je(e,t))return;i.uniform4fv(this.addr,t),Ze(e,t)}}function nw(i,t){let e=this.cache,n=t.elements;if(n===void 0){if(je(e,t))return;i.uniformMatrix2fv(this.addr,!1,t),Ze(e,t)}else{if(je(e,n))return;xg.set(n),i.uniformMatrix2fv(this.addr,!1,xg),Ze(e,n)}}function iw(i,t){let e=this.cache,n=t.elements;if(n===void 0){if(je(e,t))return;i.uniformMatrix3fv(this.addr,!1,t),Ze(e,t)}else{if(je(e,n))return;yg.set(n),i.uniformMatrix3fv(this.addr,!1,yg),Ze(e,n)}}function rw(i,t){let e=this.cache,n=t.elements;if(n===void 0){if(je(e,t))return;i.uniformMatrix4fv(this.addr,!1,t),Ze(e,t)}else{if(je(e,n))return;vg.set(n),i.uniformMatrix4fv(this.addr,!1,vg),Ze(e,n)}}function sw(i,t){let e=this.cache;e[0]!==t&&(i.uniform1i(this.addr,t),e[0]=t)}function ow(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y)&&(i.uniform2i(this.addr,t.x,t.y),e[0]=t.x,e[1]=t.y);else{if(je(e,t))return;i.uniform2iv(this.addr,t),Ze(e,t)}}function aw(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z)&&(i.uniform3i(this.addr,t.x,t.y,t.z),e[0]=t.x,e[1]=t.y,e[2]=t.z);else{if(je(e,t))return;i.uniform3iv(this.addr,t),Ze(e,t)}}function cw(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z||e[3]!==t.w)&&(i.uniform4i(this.addr,t.x,t.y,t.z,t.w),e[0]=t.x,e[1]=t.y,e[2]=t.z,e[3]=t.w);else{if(je(e,t))return;i.uniform4iv(this.addr,t),Ze(e,t)}}function lw(i,t){let e=this.cache;e[0]!==t&&(i.uniform1ui(this.addr,t),e[0]=t)}function hw(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y)&&(i.uniform2ui(this.addr,t.x,t.y),e[0]=t.x,e[1]=t.y);else{if(je(e,t))return;i.uniform2uiv(this.addr,t),Ze(e,t)}}function uw(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z)&&(i.uniform3ui(this.addr,t.x,t.y,t.z),e[0]=t.x,e[1]=t.y,e[2]=t.z);else{if(je(e,t))return;i.uniform3uiv(this.addr,t),Ze(e,t)}}function fw(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z||e[3]!==t.w)&&(i.uniform4ui(this.addr,t.x,t.y,t.z,t.w),e[0]=t.x,e[1]=t.y,e[2]=t.z,e[3]=t.w);else{if(je(e,t))return;i.uniform4uiv(this.addr,t),Ze(e,t)}}function dw(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r);let s;this.type===i.SAMPLER_2D_SHADOW?(mg.compareFunction=Ef,s=mg):s=Lg,e.setTexture2D(t||s,r)}function pw(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),e.setTexture3D(t||Ng,r)}function mw(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),e.setTextureCube(t||Og,r)}function gw(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),e.setTexture2DArray(t||Ug,r)}function _w(i){switch(i){case 5126:return KM;case 35664:return QM;case 35665:return tw;case 35666:return ew;case 35674:return nw;case 35675:return iw;case 35676:return rw;case 5124:case 35670:return sw;case 35667:case 35671:return ow;case 35668:case 35672:return aw;case 35669:case 35673:return cw;case 5125:return lw;case 36294:return hw;case 36295:return uw;case 36296:return fw;case 35678:case 36198:case 36298:case 36306:case 35682:return dw;case 35679:case 36299:case 36307:return pw;case 35680:case 36300:case 36308:case 36293:return mw;case 36289:case 36303:case 36311:case 36292:return gw}}function vw(i,t){i.uniform1fv(this.addr,t)}function yw(i,t){let e=ho(t,this.size,2);i.uniform2fv(this.addr,e)}function xw(i,t){let e=ho(t,this.size,3);i.uniform3fv(this.addr,e)}function bw(i,t){let e=ho(t,this.size,4);i.uniform4fv(this.addr,e)}function Sw(i,t){let e=ho(t,this.size,4);i.uniformMatrix2fv(this.addr,!1,e)}function Mw(i,t){let e=ho(t,this.size,9);i.uniformMatrix3fv(this.addr,!1,e)}function ww(i,t){let e=ho(t,this.size,16);i.uniformMatrix4fv(this.addr,!1,e)}function Ew(i,t){i.uniform1iv(this.addr,t)}function Tw(i,t){i.uniform2iv(this.addr,t)}function Aw(i,t){i.uniform3iv(this.addr,t)}function Cw(i,t){i.uniform4iv(this.addr,t)}function Rw(i,t){i.uniform1uiv(this.addr,t)}function Pw(i,t){i.uniform2uiv(this.addr,t)}function Iw(i,t){i.uniform3uiv(this.addr,t)}function Dw(i,t){i.uniform4uiv(this.addr,t)}function Fw(i,t,e){let n=this.cache,r=t.length,s=yh(e,r);je(n,s)||(i.uniform1iv(this.addr,s),Ze(n,s));for(let a=0;a!==r;++a)e.setTexture2D(t[a]||Lg,s[a])}function Lw(i,t,e){let n=this.cache,r=t.length,s=yh(e,r);je(n,s)||(i.uniform1iv(this.addr,s),Ze(n,s));for(let a=0;a!==r;++a)e.setTexture3D(t[a]||Ng,s[a])}function Uw(i,t,e){let n=this.cache,r=t.length,s=yh(e,r);je(n,s)||(i.uniform1iv(this.addr,s),Ze(n,s));for(let a=0;a!==r;++a)e.setTextureCube(t[a]||Og,s[a])}function Nw(i,t,e){let n=this.cache,r=t.length,s=yh(e,r);je(n,s)||(i.uniform1iv(this.addr,s),Ze(n,s));for(let a=0;a!==r;++a)e.setTexture2DArray(t[a]||Ug,s[a])}function Ow(i){switch(i){case 5126:return vw;case 35664:return yw;case 35665:return xw;case 35666:return bw;case 35674:return Sw;case 35675:return Mw;case 35676:return ww;case 5124:case 35670:return Ew;case 35667:case 35671:return Tw;case 35668:case 35672:return Aw;case 35669:case 35673:return Cw;case 5125:return Rw;case 36294:return Pw;case 36295:return Iw;case 36296:return Dw;case 35678:case 36198:case 36298:case 36306:case 35682:return Fw;case 35679:case 36299:case 36307:return Lw;case 35680:case 36300:case 36308:case 36293:return Uw;case 36289:case 36303:case 36311:case 36292:return Nw}}var kf=class{constructor(t,e,n){this.id=t,this.addr=n,this.cache=[],this.type=e.type,this.setValue=_w(e.type)}},Bf=class{constructor(t,e,n){this.id=t,this.addr=n,this.cache=[],this.type=e.type,this.size=e.size,this.setValue=Ow(e.type)}},zf=class{constructor(t){this.id=t,this.seq=[],this.map={}}setValue(t,e,n){let r=this.seq;for(let s=0,a=r.length;s!==a;++s){let l=r[s];l.setValue(t,e[l.id],n)}}},Of=/(\w+)(\])?(\[|\.)?/g;function bg(i,t){i.seq.push(t),i.map[t.id]=t}function kw(i,t,e){let n=i.name,r=n.length;for(Of.lastIndex=0;;){let s=Of.exec(n),a=Of.lastIndex,l=s[1],u=s[2]==="]",h=s[3];if(u&&(l=l|0),h===void 0||h==="["&&a+2===r){bg(e,h===void 0?new kf(l,i,t):new Bf(l,i,t));break}else{let f=e.map[l];f===void 0&&(f=new zf(l),bg(e,f)),e=f}}}var lo=class{constructor(t,e){this.seq=[],this.map={};let n=t.getProgramParameter(e,t.ACTIVE_UNIFORMS);for(let r=0;r<n;++r){let s=t.getActiveUniform(e,r),a=t.getUniformLocation(e,s.name);kw(s,a,this)}}setValue(t,e,n,r){let s=this.map[e];s!==void 0&&s.setValue(t,n,r)}setOptional(t,e,n){let r=e[n];r!==void 0&&this.setValue(t,n,r)}static upload(t,e,n,r){for(let s=0,a=e.length;s!==a;++s){let l=e[s],u=n[l.id];u.needsUpdate!==!1&&l.setValue(t,u.value,r)}}static seqWithValue(t,e){let n=[];for(let r=0,s=t.length;r!==s;++r){let a=t[r];a.id in e&&n.push(a)}return n}};function Sg(i,t,e){let n=i.createShader(t);return i.shaderSource(n,e),i.compileShader(n),n}var Bw=37297,zw=0;function Vw(i,t){let e=i.split(`
`),n=[],r=Math.max(t-6,0),s=Math.min(t+6,e.length);for(let a=r;a<s;a++){let l=a+1;n.push(`${l===t?">":" "} ${l}: ${e[a]}`)}return n.join(`
`)}var Mg=new _e;function Hw(i){Ae._getMatrix(Mg,Ae.workingColorSpace,i);let t=`mat3( ${Mg.elements.map(e=>e.toFixed(4))} )`;switch(Ae.getTransfer(i)){case Zo:return[t,"LinearTransferOETF"];case Fe:return[t,"sRGBTransferOETF"];default:return console.warn("THREE.WebGLProgram: Unsupported color space: ",i),[t,"LinearTransferOETF"]}}function wg(i,t,e){let n=i.getShaderParameter(t,i.COMPILE_STATUS),s=(i.getShaderInfoLog(t)||"").trim();if(n&&s==="")return"";let a=/ERROR: 0:(\d+)/.exec(s);if(a){let l=parseInt(a[1]);return e.toUpperCase()+`

`+s+`

`+Vw(i.getShaderSource(t),l)}else return s}function Gw(i,t){let e=Hw(t);return[`vec4 ${i}( vec4 value ) {`,`	return ${e[1]}( vec4( value.rgb * ${e[0]}, value.a ) );`,"}"].join(`
`)}function Ww(i,t){let e;switch(t){case zm:e="Linear";break;case Vm:e="Reinhard";break;case Hm:e="Cineon";break;case Gm:e="ACESFilmic";break;case Xm:e="AgX";break;case qm:e="Neutral";break;case Wm:e="Custom";break;default:console.warn("THREE.WebGLProgram: Unsupported toneMapping:",t),e="Linear"}return"vec3 "+i+"( vec3 color ) { return "+e+"ToneMapping( color ); }"}var _h=new K;function Xw(){Ae.getLuminanceCoefficients(_h);let i=_h.x.toFixed(4),t=_h.y.toFixed(4),e=_h.z.toFixed(4);return["float luminance( const in vec3 rgb ) {",`	const vec3 weights = vec3( ${i}, ${t}, ${e} );`,"	return dot( weights, rgb );","}"].join(`
`)}function qw(i){return[i.extensionClipCullDistance?"#extension GL_ANGLE_clip_cull_distance : require":"",i.extensionMultiDraw?"#extension GL_ANGLE_multi_draw : require":""].filter(Ca).join(`
`)}function $w(i){let t=[];for(let e in i){let n=i[e];n!==!1&&t.push("#define "+e+" "+n)}return t.join(`
`)}function Yw(i,t){let e={},n=i.getProgramParameter(t,i.ACTIVE_ATTRIBUTES);for(let r=0;r<n;r++){let s=i.getActiveAttrib(t,r),a=s.name,l=1;s.type===i.FLOAT_MAT2&&(l=2),s.type===i.FLOAT_MAT3&&(l=3),s.type===i.FLOAT_MAT4&&(l=4),e[a]={type:s.type,location:i.getAttribLocation(t,a),locationSize:l}}return e}function Ca(i){return i!==""}function Eg(i,t){let e=t.numSpotLightShadows+t.numSpotLightMaps-t.numSpotLightShadowsWithMaps;return i.replace(/NUM_DIR_LIGHTS/g,t.numDirLights).replace(/NUM_SPOT_LIGHTS/g,t.numSpotLights).replace(/NUM_SPOT_LIGHT_MAPS/g,t.numSpotLightMaps).replace(/NUM_SPOT_LIGHT_COORDS/g,e).replace(/NUM_RECT_AREA_LIGHTS/g,t.numRectAreaLights).replace(/NUM_POINT_LIGHTS/g,t.numPointLights).replace(/NUM_HEMI_LIGHTS/g,t.numHemiLights).replace(/NUM_DIR_LIGHT_SHADOWS/g,t.numDirLightShadows).replace(/NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS/g,t.numSpotLightShadowsWithMaps).replace(/NUM_SPOT_LIGHT_SHADOWS/g,t.numSpotLightShadows).replace(/NUM_POINT_LIGHT_SHADOWS/g,t.numPointLightShadows)}function Tg(i,t){return i.replace(/NUM_CLIPPING_PLANES/g,t.numClippingPlanes).replace(/UNION_CLIPPING_PLANES/g,t.numClippingPlanes-t.numClipIntersection)}var jw=/^[ \t]*#include +<([\w\d./]+)>/gm;function Vf(i){return i.replace(jw,Jw)}var Zw=new Map;function Jw(i,t){let e=ve[t];if(e===void 0){let n=Zw.get(t);if(n!==void 0)e=ve[n],console.warn('THREE.WebGLRenderer: Shader chunk "%s" has been deprecated. Use "%s" instead.',t,n);else throw new Error("Can not resolve #include <"+t+">")}return Vf(e)}var Kw=/#pragma unroll_loop_start\s+for\s*\(\s*int\s+i\s*=\s*(\d+)\s*;\s*i\s*<\s*(\d+)\s*;\s*i\s*\+\+\s*\)\s*{([\s\S]+?)}\s+#pragma unroll_loop_end/g;function Ag(i){return i.replace(Kw,Qw)}function Qw(i,t,e,n){let r="";for(let s=parseInt(t);s<parseInt(e);s++)r+=n.replace(/\[\s*i\s*\]/g,"[ "+s+" ]").replace(/UNROLLED_LOOP_INDEX/g,s);return r}function Cg(i){let t=`precision ${i.precision} float;
	precision ${i.precision} int;
	precision ${i.precision} sampler2D;
	precision ${i.precision} samplerCube;
	precision ${i.precision} sampler3D;
	precision ${i.precision} sampler2DArray;
	precision ${i.precision} sampler2DShadow;
	precision ${i.precision} samplerCubeShadow;
	precision ${i.precision} sampler2DArrayShadow;
	precision ${i.precision} isampler2D;
	precision ${i.precision} isampler3D;
	precision ${i.precision} isamplerCube;
	precision ${i.precision} isampler2DArray;
	precision ${i.precision} usampler2D;
	precision ${i.precision} usampler3D;
	precision ${i.precision} usamplerCube;
	precision ${i.precision} usampler2DArray;
	`;return i.precision==="highp"?t+=`
#define HIGH_PRECISION`:i.precision==="mediump"?t+=`
#define MEDIUM_PRECISION`:i.precision==="lowp"&&(t+=`
#define LOW_PRECISION`),t}function tE(i){let t="SHADOWMAP_TYPE_BASIC";return i.shadowMapType===df?t="SHADOWMAP_TYPE_PCF":i.shadowMapType===ym?t="SHADOWMAP_TYPE_PCF_SOFT":i.shadowMapType===$i&&(t="SHADOWMAP_TYPE_VSM"),t}function eE(i){let t="ENVMAP_TYPE_CUBE";if(i.envMap)switch(i.envMapMode){case us:case fs:t="ENVMAP_TYPE_CUBE";break;case ba:t="ENVMAP_TYPE_CUBE_UV";break}return t}function nE(i){let t="ENVMAP_MODE_REFLECTION";return i.envMap&&i.envMapMode===fs&&(t="ENVMAP_MODE_REFRACTION"),t}function iE(i){let t="ENVMAP_BLENDING_NONE";if(i.envMap)switch(i.combine){case Rl:t="ENVMAP_BLENDING_MULTIPLY";break;case km:t="ENVMAP_BLENDING_MIX";break;case Bm:t="ENVMAP_BLENDING_ADD";break}return t}function rE(i){let t=i.envMapCubeUVHeight;if(t===null)return null;let e=Math.log2(t)-2,n=1/t;return{texelWidth:1/(3*Math.max(Math.pow(2,e),112)),texelHeight:n,maxMip:e}}function sE(i,t,e,n){let r=i.getContext(),s=e.defines,a=e.vertexShader,l=e.fragmentShader,u=tE(e),h=eE(e),d=nE(e),f=iE(e),p=rE(e),g=qw(e),x=$w(s),b=r.createProgram(),y,_,w=e.glslVersion?"#version "+e.glslVersion+`
`:"";e.isRawShaderMaterial?(y=["#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x].filter(Ca).join(`
`),y.length>0&&(y+=`
`),_=["#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x].filter(Ca).join(`
`),_.length>0&&(_+=`
`)):(y=[Cg(e),"#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x,e.extensionClipCullDistance?"#define USE_CLIP_DISTANCE":"",e.batching?"#define USE_BATCHING":"",e.batchingColor?"#define USE_BATCHING_COLOR":"",e.instancing?"#define USE_INSTANCING":"",e.instancingColor?"#define USE_INSTANCING_COLOR":"",e.instancingMorph?"#define USE_INSTANCING_MORPH":"",e.useFog&&e.fog?"#define USE_FOG":"",e.useFog&&e.fogExp2?"#define FOG_EXP2":"",e.map?"#define USE_MAP":"",e.envMap?"#define USE_ENVMAP":"",e.envMap?"#define "+d:"",e.lightMap?"#define USE_LIGHTMAP":"",e.aoMap?"#define USE_AOMAP":"",e.bumpMap?"#define USE_BUMPMAP":"",e.normalMap?"#define USE_NORMALMAP":"",e.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",e.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",e.displacementMap?"#define USE_DISPLACEMENTMAP":"",e.emissiveMap?"#define USE_EMISSIVEMAP":"",e.anisotropy?"#define USE_ANISOTROPY":"",e.anisotropyMap?"#define USE_ANISOTROPYMAP":"",e.clearcoatMap?"#define USE_CLEARCOATMAP":"",e.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",e.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",e.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",e.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",e.specularMap?"#define USE_SPECULARMAP":"",e.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",e.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",e.roughnessMap?"#define USE_ROUGHNESSMAP":"",e.metalnessMap?"#define USE_METALNESSMAP":"",e.alphaMap?"#define USE_ALPHAMAP":"",e.alphaHash?"#define USE_ALPHAHASH":"",e.transmission?"#define USE_TRANSMISSION":"",e.transmissionMap?"#define USE_TRANSMISSIONMAP":"",e.thicknessMap?"#define USE_THICKNESSMAP":"",e.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",e.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",e.mapUv?"#define MAP_UV "+e.mapUv:"",e.alphaMapUv?"#define ALPHAMAP_UV "+e.alphaMapUv:"",e.lightMapUv?"#define LIGHTMAP_UV "+e.lightMapUv:"",e.aoMapUv?"#define AOMAP_UV "+e.aoMapUv:"",e.emissiveMapUv?"#define EMISSIVEMAP_UV "+e.emissiveMapUv:"",e.bumpMapUv?"#define BUMPMAP_UV "+e.bumpMapUv:"",e.normalMapUv?"#define NORMALMAP_UV "+e.normalMapUv:"",e.displacementMapUv?"#define DISPLACEMENTMAP_UV "+e.displacementMapUv:"",e.metalnessMapUv?"#define METALNESSMAP_UV "+e.metalnessMapUv:"",e.roughnessMapUv?"#define ROUGHNESSMAP_UV "+e.roughnessMapUv:"",e.anisotropyMapUv?"#define ANISOTROPYMAP_UV "+e.anisotropyMapUv:"",e.clearcoatMapUv?"#define CLEARCOATMAP_UV "+e.clearcoatMapUv:"",e.clearcoatNormalMapUv?"#define CLEARCOAT_NORMALMAP_UV "+e.clearcoatNormalMapUv:"",e.clearcoatRoughnessMapUv?"#define CLEARCOAT_ROUGHNESSMAP_UV "+e.clearcoatRoughnessMapUv:"",e.iridescenceMapUv?"#define IRIDESCENCEMAP_UV "+e.iridescenceMapUv:"",e.iridescenceThicknessMapUv?"#define IRIDESCENCE_THICKNESSMAP_UV "+e.iridescenceThicknessMapUv:"",e.sheenColorMapUv?"#define SHEEN_COLORMAP_UV "+e.sheenColorMapUv:"",e.sheenRoughnessMapUv?"#define SHEEN_ROUGHNESSMAP_UV "+e.sheenRoughnessMapUv:"",e.specularMapUv?"#define SPECULARMAP_UV "+e.specularMapUv:"",e.specularColorMapUv?"#define SPECULAR_COLORMAP_UV "+e.specularColorMapUv:"",e.specularIntensityMapUv?"#define SPECULAR_INTENSITYMAP_UV "+e.specularIntensityMapUv:"",e.transmissionMapUv?"#define TRANSMISSIONMAP_UV "+e.transmissionMapUv:"",e.thicknessMapUv?"#define THICKNESSMAP_UV "+e.thicknessMapUv:"",e.vertexTangents&&e.flatShading===!1?"#define USE_TANGENT":"",e.vertexColors?"#define USE_COLOR":"",e.vertexAlphas?"#define USE_COLOR_ALPHA":"",e.vertexUv1s?"#define USE_UV1":"",e.vertexUv2s?"#define USE_UV2":"",e.vertexUv3s?"#define USE_UV3":"",e.pointsUvs?"#define USE_POINTS_UV":"",e.flatShading?"#define FLAT_SHADED":"",e.skinning?"#define USE_SKINNING":"",e.morphTargets?"#define USE_MORPHTARGETS":"",e.morphNormals&&e.flatShading===!1?"#define USE_MORPHNORMALS":"",e.morphColors?"#define USE_MORPHCOLORS":"",e.morphTargetsCount>0?"#define MORPHTARGETS_TEXTURE_STRIDE "+e.morphTextureStride:"",e.morphTargetsCount>0?"#define MORPHTARGETS_COUNT "+e.morphTargetsCount:"",e.doubleSided?"#define DOUBLE_SIDED":"",e.flipSided?"#define FLIP_SIDED":"",e.shadowMapEnabled?"#define USE_SHADOWMAP":"",e.shadowMapEnabled?"#define "+u:"",e.sizeAttenuation?"#define USE_SIZEATTENUATION":"",e.numLightProbes>0?"#define USE_LIGHT_PROBES":"",e.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",e.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 modelMatrix;","uniform mat4 modelViewMatrix;","uniform mat4 projectionMatrix;","uniform mat4 viewMatrix;","uniform mat3 normalMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;","#ifdef USE_INSTANCING","	attribute mat4 instanceMatrix;","#endif","#ifdef USE_INSTANCING_COLOR","	attribute vec3 instanceColor;","#endif","#ifdef USE_INSTANCING_MORPH","	uniform sampler2D morphTexture;","#endif","attribute vec3 position;","attribute vec3 normal;","attribute vec2 uv;","#ifdef USE_UV1","	attribute vec2 uv1;","#endif","#ifdef USE_UV2","	attribute vec2 uv2;","#endif","#ifdef USE_UV3","	attribute vec2 uv3;","#endif","#ifdef USE_TANGENT","	attribute vec4 tangent;","#endif","#if defined( USE_COLOR_ALPHA )","	attribute vec4 color;","#elif defined( USE_COLOR )","	attribute vec3 color;","#endif","#ifdef USE_SKINNING","	attribute vec4 skinIndex;","	attribute vec4 skinWeight;","#endif",`
`].filter(Ca).join(`
`),_=[Cg(e),"#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x,e.useFog&&e.fog?"#define USE_FOG":"",e.useFog&&e.fogExp2?"#define FOG_EXP2":"",e.alphaToCoverage?"#define ALPHA_TO_COVERAGE":"",e.map?"#define USE_MAP":"",e.matcap?"#define USE_MATCAP":"",e.envMap?"#define USE_ENVMAP":"",e.envMap?"#define "+h:"",e.envMap?"#define "+d:"",e.envMap?"#define "+f:"",p?"#define CUBEUV_TEXEL_WIDTH "+p.texelWidth:"",p?"#define CUBEUV_TEXEL_HEIGHT "+p.texelHeight:"",p?"#define CUBEUV_MAX_MIP "+p.maxMip+".0":"",e.lightMap?"#define USE_LIGHTMAP":"",e.aoMap?"#define USE_AOMAP":"",e.bumpMap?"#define USE_BUMPMAP":"",e.normalMap?"#define USE_NORMALMAP":"",e.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",e.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",e.emissiveMap?"#define USE_EMISSIVEMAP":"",e.anisotropy?"#define USE_ANISOTROPY":"",e.anisotropyMap?"#define USE_ANISOTROPYMAP":"",e.clearcoat?"#define USE_CLEARCOAT":"",e.clearcoatMap?"#define USE_CLEARCOATMAP":"",e.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",e.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",e.dispersion?"#define USE_DISPERSION":"",e.iridescence?"#define USE_IRIDESCENCE":"",e.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",e.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",e.specularMap?"#define USE_SPECULARMAP":"",e.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",e.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",e.roughnessMap?"#define USE_ROUGHNESSMAP":"",e.metalnessMap?"#define USE_METALNESSMAP":"",e.alphaMap?"#define USE_ALPHAMAP":"",e.alphaTest?"#define USE_ALPHATEST":"",e.alphaHash?"#define USE_ALPHAHASH":"",e.sheen?"#define USE_SHEEN":"",e.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",e.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",e.transmission?"#define USE_TRANSMISSION":"",e.transmissionMap?"#define USE_TRANSMISSIONMAP":"",e.thicknessMap?"#define USE_THICKNESSMAP":"",e.vertexTangents&&e.flatShading===!1?"#define USE_TANGENT":"",e.vertexColors||e.instancingColor||e.batchingColor?"#define USE_COLOR":"",e.vertexAlphas?"#define USE_COLOR_ALPHA":"",e.vertexUv1s?"#define USE_UV1":"",e.vertexUv2s?"#define USE_UV2":"",e.vertexUv3s?"#define USE_UV3":"",e.pointsUvs?"#define USE_POINTS_UV":"",e.gradientMap?"#define USE_GRADIENTMAP":"",e.flatShading?"#define FLAT_SHADED":"",e.doubleSided?"#define DOUBLE_SIDED":"",e.flipSided?"#define FLIP_SIDED":"",e.shadowMapEnabled?"#define USE_SHADOWMAP":"",e.shadowMapEnabled?"#define "+u:"",e.premultipliedAlpha?"#define PREMULTIPLIED_ALPHA":"",e.numLightProbes>0?"#define USE_LIGHT_PROBES":"",e.decodeVideoTexture?"#define DECODE_VIDEO_TEXTURE":"",e.decodeVideoTextureEmissive?"#define DECODE_VIDEO_TEXTURE_EMISSIVE":"",e.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",e.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 viewMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;",e.toneMapping!==hr?"#define TONE_MAPPING":"",e.toneMapping!==hr?ve.tonemapping_pars_fragment:"",e.toneMapping!==hr?Ww("toneMapping",e.toneMapping):"",e.dithering?"#define DITHERING":"",e.opaque?"#define OPAQUE":"",ve.colorspace_pars_fragment,Gw("linearToOutputTexel",e.outputColorSpace),Xw(),e.useDepthPacking?"#define DEPTH_PACKING "+e.depthPacking:"",`
`].filter(Ca).join(`
`)),a=Vf(a),a=Eg(a,e),a=Tg(a,e),l=Vf(l),l=Eg(l,e),l=Tg(l,e),a=Ag(a),l=Ag(l),e.isRawShaderMaterial!==!0&&(w=`#version 300 es
`,y=[g,"#define attribute in","#define varying out","#define texture2D texture"].join(`
`)+`
`+y,_=["#define varying in",e.glslVersion===Tf?"":"layout(location = 0) out highp vec4 pc_fragColor;",e.glslVersion===Tf?"":"#define gl_FragColor pc_fragColor","#define gl_FragDepthEXT gl_FragDepth","#define texture2D texture","#define textureCube texture","#define texture2DProj textureProj","#define texture2DLodEXT textureLod","#define texture2DProjLodEXT textureProjLod","#define textureCubeLodEXT textureLod","#define texture2DGradEXT textureGrad","#define texture2DProjGradEXT textureProjGrad","#define textureCubeGradEXT textureGrad"].join(`
`)+`
`+_);let E=w+y+a,S=w+_+l,A=Sg(r,r.VERTEX_SHADER,E),C=Sg(r,r.FRAGMENT_SHADER,S);r.attachShader(b,A),r.attachShader(b,C),e.index0AttributeName!==void 0?r.bindAttribLocation(b,0,e.index0AttributeName):e.morphTargets===!0&&r.bindAttribLocation(b,0,"position"),r.linkProgram(b);function L(B){if(i.debug.checkShaderErrors){let U=r.getProgramInfoLog(b)||"",G=r.getShaderInfoLog(A)||"",W=r.getShaderInfoLog(C)||"",$=U.trim(),q=G.trim(),Y=W.trim(),X=!0,j=!0;if(r.getProgramParameter(b,r.LINK_STATUS)===!1)if(X=!1,typeof i.debug.onShaderError=="function")i.debug.onShaderError(r,b,A,C);else{let et=wg(r,A,"vertex"),yt=wg(r,C,"fragment");console.error("THREE.WebGLProgram: Shader Error "+r.getError()+" - VALIDATE_STATUS "+r.getProgramParameter(b,r.VALIDATE_STATUS)+`

Material Name: `+B.name+`
Material Type: `+B.type+`

Program Info Log: `+$+`
`+et+`
`+yt)}else $!==""?console.warn("THREE.WebGLProgram: Program Info Log:",$):(q===""||Y==="")&&(j=!1);j&&(B.diagnostics={runnable:X,programLog:$,vertexShader:{log:q,prefix:y},fragmentShader:{log:Y,prefix:_}})}r.deleteShader(A),r.deleteShader(C),I=new lo(r,b),R=Yw(r,b)}let I;this.getUniforms=function(){return I===void 0&&L(this),I};let R;this.getAttributes=function(){return R===void 0&&L(this),R};let P=e.rendererExtensionParallelShaderCompile===!1;return this.isReady=function(){return P===!1&&(P=r.getProgramParameter(b,Bw)),P},this.destroy=function(){n.releaseStatesOfProgram(this),r.deleteProgram(b),this.program=void 0},this.type=e.shaderType,this.name=e.shaderName,this.id=zw++,this.cacheKey=t,this.usedTimes=1,this.program=b,this.vertexShader=A,this.fragmentShader=C,this}var oE=0,Hf=class{constructor(){this.shaderCache=new Map,this.materialCache=new Map}update(t){let e=t.vertexShader,n=t.fragmentShader,r=this._getShaderStage(e),s=this._getShaderStage(n),a=this._getShaderCacheForMaterial(t);return a.has(r)===!1&&(a.add(r),r.usedTimes++),a.has(s)===!1&&(a.add(s),s.usedTimes++),this}remove(t){let e=this.materialCache.get(t);for(let n of e)n.usedTimes--,n.usedTimes===0&&this.shaderCache.delete(n.code);return this.materialCache.delete(t),this}getVertexShaderID(t){return this._getShaderStage(t.vertexShader).id}getFragmentShaderID(t){return this._getShaderStage(t.fragmentShader).id}dispose(){this.shaderCache.clear(),this.materialCache.clear()}_getShaderCacheForMaterial(t){let e=this.materialCache,n=e.get(t);return n===void 0&&(n=new Set,e.set(t,n)),n}_getShaderStage(t){let e=this.shaderCache,n=e.get(t);return n===void 0&&(n=new Gf(t),e.set(t,n)),n}},Gf=class{constructor(t){this.id=oE++,this.code=t,this.usedTimes=0}};function aE(i,t,e,n,r,s,a){let l=new ta,u=new Hf,h=new Set,d=[],f=r.logarithmicDepthBuffer,p=r.vertexTextures,g=r.precision,x={MeshDepthMaterial:"depth",MeshDistanceMaterial:"distanceRGBA",MeshNormalMaterial:"normal",MeshBasicMaterial:"basic",MeshLambertMaterial:"lambert",MeshPhongMaterial:"phong",MeshToonMaterial:"toon",MeshStandardMaterial:"physical",MeshPhysicalMaterial:"physical",MeshMatcapMaterial:"matcap",LineBasicMaterial:"basic",LineDashedMaterial:"dashed",PointsMaterial:"points",ShadowMaterial:"shadow",SpriteMaterial:"sprite"};function b(R){return h.add(R),R===0?"uv":`uv${R}`}function y(R,P,B,U,G){let W=U.fog,$=G.geometry,q=R.isMeshStandardMaterial?U.environment:null,Y=(R.isMeshStandardMaterial?e:t).get(R.envMap||q),X=Y&&Y.mapping===ba?Y.image.height:null,j=x[R.type];R.precision!==null&&(g=r.getMaxPrecision(R.precision),g!==R.precision&&console.warn("THREE.WebGLProgram.getParameters:",R.precision,"not supported, using",g,"instead."));let et=$.morphAttributes.position||$.morphAttributes.normal||$.morphAttributes.color,yt=et!==void 0?et.length:0,Ut=0;$.morphAttributes.position!==void 0&&(Ut=1),$.morphAttributes.normal!==void 0&&(Ut=2),$.morphAttributes.color!==void 0&&(Ut=3);let pt,It,Ot,it;if(j){let ye=Yi[j];pt=ye.vertexShader,It=ye.fragmentShader}else pt=R.vertexShader,It=R.fragmentShader,u.update(R),Ot=u.getVertexShaderID(R),it=u.getFragmentShaderID(R);let ot=i.getRenderTarget(),ft=i.state.buffers.depth.getReversed(),kt=G.isInstancedMesh===!0,Mt=G.isBatchedMesh===!0,dt=!!R.map,Dt=!!R.matcap,H=!!Y,ae=!!R.aoMap,Xt=!!R.lightMap,Zt=!!R.bumpMap,Ht=!!R.normalMap,fe=!!R.displacementMap,ht=!!R.emissiveMap,Ft=!!R.metalnessMap,de=!!R.roughnessMap,ne=R.anisotropy>0,z=R.clearcoat>0,N=R.dispersion>0,Q=R.iridescence>0,mt=R.sheen>0,bt=R.transmission>0,at=ne&&!!R.anisotropyMap,Gt=z&&!!R.clearcoatMap,Rt=z&&!!R.clearcoatNormalMap,Kt=z&&!!R.clearcoatRoughnessMap,Qt=Q&&!!R.iridescenceMap,Et=Q&&!!R.iridescenceThicknessMap,Bt=mt&&!!R.sheenColorMap,ue=mt&&!!R.sheenRoughnessMap,te=!!R.specularMap,zt=!!R.specularColorMap,ge=!!R.specularIntensityMap,Z=bt&&!!R.transmissionMap,Pt=bt&&!!R.thicknessMap,Lt=!!R.gradientMap,Yt=!!R.alphaMap,At=R.alphaTest>0,xt=!!R.alphaHash,$t=!!R.extensions,ct=hr;R.toneMapped&&(ot===null||ot.isXRRenderTarget===!0)&&(ct=i.toneMapping);let gt={shaderID:j,shaderType:R.type,shaderName:R.name,vertexShader:pt,fragmentShader:It,defines:R.defines,customVertexShaderID:Ot,customFragmentShaderID:it,isRawShaderMaterial:R.isRawShaderMaterial===!0,glslVersion:R.glslVersion,precision:g,batching:Mt,batchingColor:Mt&&G._colorsTexture!==null,instancing:kt,instancingColor:kt&&G.instanceColor!==null,instancingMorph:kt&&G.morphTexture!==null,supportsVertexTextures:p,outputColorSpace:ot===null?i.outputColorSpace:ot.isXRRenderTarget===!0?ot.texture.colorSpace:cs,alphaToCoverage:!!R.alphaToCoverage,map:dt,matcap:Dt,envMap:H,envMapMode:H&&Y.mapping,envMapCubeUVHeight:X,aoMap:ae,lightMap:Xt,bumpMap:Zt,normalMap:Ht,displacementMap:p&&fe,emissiveMap:ht,normalMapObjectSpace:Ht&&R.normalMapType===Zm,normalMapTangentSpace:Ht&&R.normalMapType===ph,metalnessMap:Ft,roughnessMap:de,anisotropy:ne,anisotropyMap:at,clearcoat:z,clearcoatMap:Gt,clearcoatNormalMap:Rt,clearcoatRoughnessMap:Kt,dispersion:N,iridescence:Q,iridescenceMap:Qt,iridescenceThicknessMap:Et,sheen:mt,sheenColorMap:Bt,sheenRoughnessMap:ue,specularMap:te,specularColorMap:zt,specularIntensityMap:ge,transmission:bt,transmissionMap:Z,thicknessMap:Pt,gradientMap:Lt,opaque:R.transparent===!1&&R.blending===os&&R.alphaToCoverage===!1,alphaMap:Yt,alphaTest:At,alphaHash:xt,combine:R.combine,mapUv:dt&&b(R.map.channel),aoMapUv:ae&&b(R.aoMap.channel),lightMapUv:Xt&&b(R.lightMap.channel),bumpMapUv:Zt&&b(R.bumpMap.channel),normalMapUv:Ht&&b(R.normalMap.channel),displacementMapUv:fe&&b(R.displacementMap.channel),emissiveMapUv:ht&&b(R.emissiveMap.channel),metalnessMapUv:Ft&&b(R.metalnessMap.channel),roughnessMapUv:de&&b(R.roughnessMap.channel),anisotropyMapUv:at&&b(R.anisotropyMap.channel),clearcoatMapUv:Gt&&b(R.clearcoatMap.channel),clearcoatNormalMapUv:Rt&&b(R.clearcoatNormalMap.channel),clearcoatRoughnessMapUv:Kt&&b(R.clearcoatRoughnessMap.channel),iridescenceMapUv:Qt&&b(R.iridescenceMap.channel),iridescenceThicknessMapUv:Et&&b(R.iridescenceThicknessMap.channel),sheenColorMapUv:Bt&&b(R.sheenColorMap.channel),sheenRoughnessMapUv:ue&&b(R.sheenRoughnessMap.channel),specularMapUv:te&&b(R.specularMap.channel),specularColorMapUv:zt&&b(R.specularColorMap.channel),specularIntensityMapUv:ge&&b(R.specularIntensityMap.channel),transmissionMapUv:Z&&b(R.transmissionMap.channel),thicknessMapUv:Pt&&b(R.thicknessMap.channel),alphaMapUv:Yt&&b(R.alphaMap.channel),vertexTangents:!!$.attributes.tangent&&(Ht||ne),vertexColors:R.vertexColors,vertexAlphas:R.vertexColors===!0&&!!$.attributes.color&&$.attributes.color.itemSize===4,pointsUvs:G.isPoints===!0&&!!$.attributes.uv&&(dt||Yt),fog:!!W,useFog:R.fog===!0,fogExp2:!!W&&W.isFogExp2,flatShading:R.flatShading===!0&&R.wireframe===!1,sizeAttenuation:R.sizeAttenuation===!0,logarithmicDepthBuffer:f,reversedDepthBuffer:ft,skinning:G.isSkinnedMesh===!0,morphTargets:$.morphAttributes.position!==void 0,morphNormals:$.morphAttributes.normal!==void 0,morphColors:$.morphAttributes.color!==void 0,morphTargetsCount:yt,morphTextureStride:Ut,numDirLights:P.directional.length,numPointLights:P.point.length,numSpotLights:P.spot.length,numSpotLightMaps:P.spotLightMap.length,numRectAreaLights:P.rectArea.length,numHemiLights:P.hemi.length,numDirLightShadows:P.directionalShadowMap.length,numPointLightShadows:P.pointShadowMap.length,numSpotLightShadows:P.spotShadowMap.length,numSpotLightShadowsWithMaps:P.numSpotLightShadowsWithMaps,numLightProbes:P.numLightProbes,numClippingPlanes:a.numPlanes,numClipIntersection:a.numIntersection,dithering:R.dithering,shadowMapEnabled:i.shadowMap.enabled&&B.length>0,shadowMapType:i.shadowMap.type,toneMapping:ct,decodeVideoTexture:dt&&R.map.isVideoTexture===!0&&Ae.getTransfer(R.map.colorSpace)===Fe,decodeVideoTextureEmissive:ht&&R.emissiveMap.isVideoTexture===!0&&Ae.getTransfer(R.emissiveMap.colorSpace)===Fe,premultipliedAlpha:R.premultipliedAlpha,doubleSided:R.side===Rn,flipSided:R.side===fn,useDepthPacking:R.depthPacking>=0,depthPacking:R.depthPacking||0,index0AttributeName:R.index0AttributeName,extensionClipCullDistance:$t&&R.extensions.clipCullDistance===!0&&n.has("WEBGL_clip_cull_distance"),extensionMultiDraw:($t&&R.extensions.multiDraw===!0||Mt)&&n.has("WEBGL_multi_draw"),rendererExtensionParallelShaderCompile:n.has("KHR_parallel_shader_compile"),customProgramCacheKey:R.customProgramCacheKey()};return gt.vertexUv1s=h.has(1),gt.vertexUv2s=h.has(2),gt.vertexUv3s=h.has(3),h.clear(),gt}function _(R){let P=[];if(R.shaderID?P.push(R.shaderID):(P.push(R.customVertexShaderID),P.push(R.customFragmentShaderID)),R.defines!==void 0)for(let B in R.defines)P.push(B),P.push(R.defines[B]);return R.isRawShaderMaterial===!1&&(w(P,R),E(P,R),P.push(i.outputColorSpace)),P.push(R.customProgramCacheKey),P.join()}function w(R,P){R.push(P.precision),R.push(P.outputColorSpace),R.push(P.envMapMode),R.push(P.envMapCubeUVHeight),R.push(P.mapUv),R.push(P.alphaMapUv),R.push(P.lightMapUv),R.push(P.aoMapUv),R.push(P.bumpMapUv),R.push(P.normalMapUv),R.push(P.displacementMapUv),R.push(P.emissiveMapUv),R.push(P.metalnessMapUv),R.push(P.roughnessMapUv),R.push(P.anisotropyMapUv),R.push(P.clearcoatMapUv),R.push(P.clearcoatNormalMapUv),R.push(P.clearcoatRoughnessMapUv),R.push(P.iridescenceMapUv),R.push(P.iridescenceThicknessMapUv),R.push(P.sheenColorMapUv),R.push(P.sheenRoughnessMapUv),R.push(P.specularMapUv),R.push(P.specularColorMapUv),R.push(P.specularIntensityMapUv),R.push(P.transmissionMapUv),R.push(P.thicknessMapUv),R.push(P.combine),R.push(P.fogExp2),R.push(P.sizeAttenuation),R.push(P.morphTargetsCount),R.push(P.morphAttributeCount),R.push(P.numDirLights),R.push(P.numPointLights),R.push(P.numSpotLights),R.push(P.numSpotLightMaps),R.push(P.numHemiLights),R.push(P.numRectAreaLights),R.push(P.numDirLightShadows),R.push(P.numPointLightShadows),R.push(P.numSpotLightShadows),R.push(P.numSpotLightShadowsWithMaps),R.push(P.numLightProbes),R.push(P.shadowMapType),R.push(P.toneMapping),R.push(P.numClippingPlanes),R.push(P.numClipIntersection),R.push(P.depthPacking)}function E(R,P){l.disableAll(),P.supportsVertexTextures&&l.enable(0),P.instancing&&l.enable(1),P.instancingColor&&l.enable(2),P.instancingMorph&&l.enable(3),P.matcap&&l.enable(4),P.envMap&&l.enable(5),P.normalMapObjectSpace&&l.enable(6),P.normalMapTangentSpace&&l.enable(7),P.clearcoat&&l.enable(8),P.iridescence&&l.enable(9),P.alphaTest&&l.enable(10),P.vertexColors&&l.enable(11),P.vertexAlphas&&l.enable(12),P.vertexUv1s&&l.enable(13),P.vertexUv2s&&l.enable(14),P.vertexUv3s&&l.enable(15),P.vertexTangents&&l.enable(16),P.anisotropy&&l.enable(17),P.alphaHash&&l.enable(18),P.batching&&l.enable(19),P.dispersion&&l.enable(20),P.batchingColor&&l.enable(21),P.gradientMap&&l.enable(22),R.push(l.mask),l.disableAll(),P.fog&&l.enable(0),P.useFog&&l.enable(1),P.flatShading&&l.enable(2),P.logarithmicDepthBuffer&&l.enable(3),P.reversedDepthBuffer&&l.enable(4),P.skinning&&l.enable(5),P.morphTargets&&l.enable(6),P.morphNormals&&l.enable(7),P.morphColors&&l.enable(8),P.premultipliedAlpha&&l.enable(9),P.shadowMapEnabled&&l.enable(10),P.doubleSided&&l.enable(11),P.flipSided&&l.enable(12),P.useDepthPacking&&l.enable(13),P.dithering&&l.enable(14),P.transmission&&l.enable(15),P.sheen&&l.enable(16),P.opaque&&l.enable(17),P.pointsUvs&&l.enable(18),P.decodeVideoTexture&&l.enable(19),P.decodeVideoTextureEmissive&&l.enable(20),P.alphaToCoverage&&l.enable(21),R.push(l.mask)}function S(R){let P=x[R.type],B;if(P){let U=Yi[P];B=ag.clone(U.uniforms)}else B=R.uniforms;return B}function A(R,P){let B;for(let U=0,G=d.length;U<G;U++){let W=d[U];if(W.cacheKey===P){B=W,++B.usedTimes;break}}return B===void 0&&(B=new sE(i,P,R,s),d.push(B)),B}function C(R){if(--R.usedTimes===0){let P=d.indexOf(R);d[P]=d[d.length-1],d.pop(),R.destroy()}}function L(R){u.remove(R)}function I(){u.dispose()}return{getParameters:y,getProgramCacheKey:_,getUniforms:S,acquireProgram:A,releaseProgram:C,releaseShaderCache:L,programs:d,dispose:I}}function cE(){let i=new WeakMap;function t(a){return i.has(a)}function e(a){let l=i.get(a);return l===void 0&&(l={},i.set(a,l)),l}function n(a){i.delete(a)}function r(a,l,u){i.get(a)[l]=u}function s(){i=new WeakMap}return{has:t,get:e,remove:n,update:r,dispose:s}}function lE(i,t){return i.groupOrder!==t.groupOrder?i.groupOrder-t.groupOrder:i.renderOrder!==t.renderOrder?i.renderOrder-t.renderOrder:i.material.id!==t.material.id?i.material.id-t.material.id:i.z!==t.z?i.z-t.z:i.id-t.id}function Rg(i,t){return i.groupOrder!==t.groupOrder?i.groupOrder-t.groupOrder:i.renderOrder!==t.renderOrder?i.renderOrder-t.renderOrder:i.z!==t.z?t.z-i.z:i.id-t.id}function Pg(){let i=[],t=0,e=[],n=[],r=[];function s(){t=0,e.length=0,n.length=0,r.length=0}function a(f,p,g,x,b,y){let _=i[t];return _===void 0?(_={id:f.id,object:f,geometry:p,material:g,groupOrder:x,renderOrder:f.renderOrder,z:b,group:y},i[t]=_):(_.id=f.id,_.object=f,_.geometry=p,_.material=g,_.groupOrder=x,_.renderOrder=f.renderOrder,_.z=b,_.group=y),t++,_}function l(f,p,g,x,b,y){let _=a(f,p,g,x,b,y);g.transmission>0?n.push(_):g.transparent===!0?r.push(_):e.push(_)}function u(f,p,g,x,b,y){let _=a(f,p,g,x,b,y);g.transmission>0?n.unshift(_):g.transparent===!0?r.unshift(_):e.unshift(_)}function h(f,p){e.length>1&&e.sort(f||lE),n.length>1&&n.sort(p||Rg),r.length>1&&r.sort(p||Rg)}function d(){for(let f=t,p=i.length;f<p;f++){let g=i[f];if(g.id===null)break;g.id=null,g.object=null,g.geometry=null,g.material=null,g.group=null}}return{opaque:e,transmissive:n,transparent:r,init:s,push:l,unshift:u,finish:d,sort:h}}function hE(){let i=new WeakMap;function t(n,r){let s=i.get(n),a;return s===void 0?(a=new Pg,i.set(n,[a])):r>=s.length?(a=new Pg,s.push(a)):a=s[r],a}function e(){i=new WeakMap}return{get:t,dispose:e}}function uE(){let i={};return{get:function(t){if(i[t.id]!==void 0)return i[t.id];let e;switch(t.type){case"DirectionalLight":e={direction:new K,color:new qt};break;case"SpotLight":e={position:new K,direction:new K,color:new qt,distance:0,coneCos:0,penumbraCos:0,decay:0};break;case"PointLight":e={position:new K,color:new qt,distance:0,decay:0};break;case"HemisphereLight":e={direction:new K,skyColor:new qt,groundColor:new qt};break;case"RectAreaLight":e={color:new qt,position:new K,halfWidth:new K,halfHeight:new K};break}return i[t.id]=e,e}}}function fE(){let i={};return{get:function(t){if(i[t.id]!==void 0)return i[t.id];let e;switch(t.type){case"DirectionalLight":e={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new me};break;case"SpotLight":e={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new me};break;case"PointLight":e={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new me,shadowCameraNear:1,shadowCameraFar:1e3};break}return i[t.id]=e,e}}}var dE=0;function pE(i,t){return(t.castShadow?2:0)-(i.castShadow?2:0)+(t.map?1:0)-(i.map?1:0)}function mE(i){let t=new uE,e=fE(),n={version:0,hash:{directionalLength:-1,pointLength:-1,spotLength:-1,rectAreaLength:-1,hemiLength:-1,numDirectionalShadows:-1,numPointShadows:-1,numSpotShadows:-1,numSpotMaps:-1,numLightProbes:-1},ambient:[0,0,0],probe:[],directional:[],directionalShadow:[],directionalShadowMap:[],directionalShadowMatrix:[],spot:[],spotLightMap:[],spotShadow:[],spotShadowMap:[],spotLightMatrix:[],rectArea:[],rectAreaLTC1:null,rectAreaLTC2:null,point:[],pointShadow:[],pointShadowMap:[],pointShadowMatrix:[],hemi:[],numSpotLightShadowsWithMaps:0,numLightProbes:0};for(let h=0;h<9;h++)n.probe.push(new K);let r=new K,s=new Le,a=new Le;function l(h){let d=0,f=0,p=0;for(let R=0;R<9;R++)n.probe[R].set(0,0,0);let g=0,x=0,b=0,y=0,_=0,w=0,E=0,S=0,A=0,C=0,L=0;h.sort(pE);for(let R=0,P=h.length;R<P;R++){let B=h[R],U=B.color,G=B.intensity,W=B.distance,$=B.shadow&&B.shadow.map?B.shadow.map.texture:null;if(B.isAmbientLight)d+=U.r*G,f+=U.g*G,p+=U.b*G;else if(B.isLightProbe){for(let q=0;q<9;q++)n.probe[q].addScaledVector(B.sh.coefficients[q],G);L++}else if(B.isDirectionalLight){let q=t.get(B);if(q.color.copy(B.color).multiplyScalar(B.intensity),B.castShadow){let Y=B.shadow,X=e.get(B);X.shadowIntensity=Y.intensity,X.shadowBias=Y.bias,X.shadowNormalBias=Y.normalBias,X.shadowRadius=Y.radius,X.shadowMapSize=Y.mapSize,n.directionalShadow[g]=X,n.directionalShadowMap[g]=$,n.directionalShadowMatrix[g]=B.shadow.matrix,w++}n.directional[g]=q,g++}else if(B.isSpotLight){let q=t.get(B);q.position.setFromMatrixPosition(B.matrixWorld),q.color.copy(U).multiplyScalar(G),q.distance=W,q.coneCos=Math.cos(B.angle),q.penumbraCos=Math.cos(B.angle*(1-B.penumbra)),q.decay=B.decay,n.spot[b]=q;let Y=B.shadow;if(B.map&&(n.spotLightMap[A]=B.map,A++,Y.updateMatrices(B),B.castShadow&&C++),n.spotLightMatrix[b]=Y.matrix,B.castShadow){let X=e.get(B);X.shadowIntensity=Y.intensity,X.shadowBias=Y.bias,X.shadowNormalBias=Y.normalBias,X.shadowRadius=Y.radius,X.shadowMapSize=Y.mapSize,n.spotShadow[b]=X,n.spotShadowMap[b]=$,S++}b++}else if(B.isRectAreaLight){let q=t.get(B);q.color.copy(U).multiplyScalar(G),q.halfWidth.set(B.width*.5,0,0),q.halfHeight.set(0,B.height*.5,0),n.rectArea[y]=q,y++}else if(B.isPointLight){let q=t.get(B);if(q.color.copy(B.color).multiplyScalar(B.intensity),q.distance=B.distance,q.decay=B.decay,B.castShadow){let Y=B.shadow,X=e.get(B);X.shadowIntensity=Y.intensity,X.shadowBias=Y.bias,X.shadowNormalBias=Y.normalBias,X.shadowRadius=Y.radius,X.shadowMapSize=Y.mapSize,X.shadowCameraNear=Y.camera.near,X.shadowCameraFar=Y.camera.far,n.pointShadow[x]=X,n.pointShadowMap[x]=$,n.pointShadowMatrix[x]=B.shadow.matrix,E++}n.point[x]=q,x++}else if(B.isHemisphereLight){let q=t.get(B);q.skyColor.copy(B.color).multiplyScalar(G),q.groundColor.copy(B.groundColor).multiplyScalar(G),n.hemi[_]=q,_++}}y>0&&(i.has("OES_texture_float_linear")===!0?(n.rectAreaLTC1=Vt.LTC_FLOAT_1,n.rectAreaLTC2=Vt.LTC_FLOAT_2):(n.rectAreaLTC1=Vt.LTC_HALF_1,n.rectAreaLTC2=Vt.LTC_HALF_2)),n.ambient[0]=d,n.ambient[1]=f,n.ambient[2]=p;let I=n.hash;(I.directionalLength!==g||I.pointLength!==x||I.spotLength!==b||I.rectAreaLength!==y||I.hemiLength!==_||I.numDirectionalShadows!==w||I.numPointShadows!==E||I.numSpotShadows!==S||I.numSpotMaps!==A||I.numLightProbes!==L)&&(n.directional.length=g,n.spot.length=b,n.rectArea.length=y,n.point.length=x,n.hemi.length=_,n.directionalShadow.length=w,n.directionalShadowMap.length=w,n.pointShadow.length=E,n.pointShadowMap.length=E,n.spotShadow.length=S,n.spotShadowMap.length=S,n.directionalShadowMatrix.length=w,n.pointShadowMatrix.length=E,n.spotLightMatrix.length=S+A-C,n.spotLightMap.length=A,n.numSpotLightShadowsWithMaps=C,n.numLightProbes=L,I.directionalLength=g,I.pointLength=x,I.spotLength=b,I.rectAreaLength=y,I.hemiLength=_,I.numDirectionalShadows=w,I.numPointShadows=E,I.numSpotShadows=S,I.numSpotMaps=A,I.numLightProbes=L,n.version=dE++)}function u(h,d){let f=0,p=0,g=0,x=0,b=0,y=d.matrixWorldInverse;for(let _=0,w=h.length;_<w;_++){let E=h[_];if(E.isDirectionalLight){let S=n.directional[f];S.direction.setFromMatrixPosition(E.matrixWorld),r.setFromMatrixPosition(E.target.matrixWorld),S.direction.sub(r),S.direction.transformDirection(y),f++}else if(E.isSpotLight){let S=n.spot[g];S.position.setFromMatrixPosition(E.matrixWorld),S.position.applyMatrix4(y),S.direction.setFromMatrixPosition(E.matrixWorld),r.setFromMatrixPosition(E.target.matrixWorld),S.direction.sub(r),S.direction.transformDirection(y),g++}else if(E.isRectAreaLight){let S=n.rectArea[x];S.position.setFromMatrixPosition(E.matrixWorld),S.position.applyMatrix4(y),a.identity(),s.copy(E.matrixWorld),s.premultiply(y),a.extractRotation(s),S.halfWidth.set(E.width*.5,0,0),S.halfHeight.set(0,E.height*.5,0),S.halfWidth.applyMatrix4(a),S.halfHeight.applyMatrix4(a),x++}else if(E.isPointLight){let S=n.point[p];S.position.setFromMatrixPosition(E.matrixWorld),S.position.applyMatrix4(y),p++}else if(E.isHemisphereLight){let S=n.hemi[b];S.direction.setFromMatrixPosition(E.matrixWorld),S.direction.transformDirection(y),b++}}}return{setup:l,setupView:u,state:n}}function Ig(i){let t=new mE(i),e=[],n=[];function r(d){h.camera=d,e.length=0,n.length=0}function s(d){e.push(d)}function a(d){n.push(d)}function l(){t.setup(e)}function u(d){t.setupView(e,d)}let h={lightsArray:e,shadowsArray:n,camera:null,lights:t,transmissionRenderTarget:{}};return{init:r,state:h,setupLights:l,setupLightsView:u,pushLight:s,pushShadow:a}}function gE(i){let t=new WeakMap;function e(r,s=0){let a=t.get(r),l;return a===void 0?(l=new Ig(i),t.set(r,[l])):s>=a.length?(l=new Ig(i),a.push(l)):l=a[s],l}function n(){t=new WeakMap}return{get:e,dispose:n}}var _E=`void main() {
	gl_Position = vec4( position, 1.0 );
}`,vE=`uniform sampler2D shadow_pass;
uniform vec2 resolution;
uniform float radius;
#include <packing>
void main() {
	const float samples = float( VSM_SAMPLES );
	float mean = 0.0;
	float squared_mean = 0.0;
	float uvStride = samples <= 1.0 ? 0.0 : 2.0 / ( samples - 1.0 );
	float uvStart = samples <= 1.0 ? 0.0 : - 1.0;
	for ( float i = 0.0; i < samples; i ++ ) {
		float uvOffset = uvStart + i * uvStride;
		#ifdef HORIZONTAL_PASS
			vec2 distribution = unpackRGBATo2Half( texture2D( shadow_pass, ( gl_FragCoord.xy + vec2( uvOffset, 0.0 ) * radius ) / resolution ) );
			mean += distribution.x;
			squared_mean += distribution.y * distribution.y + distribution.x * distribution.x;
		#else
			float depth = unpackRGBAToDepth( texture2D( shadow_pass, ( gl_FragCoord.xy + vec2( 0.0, uvOffset ) * radius ) / resolution ) );
			mean += depth;
			squared_mean += depth * depth;
		#endif
	}
	mean = mean / samples;
	squared_mean = squared_mean / samples;
	float std_dev = sqrt( squared_mean - mean * mean );
	gl_FragColor = pack2HalfToRGBA( vec2( mean, std_dev ) );
}`;function yE(i,t,e){let n=new eo,r=new me,s=new me,a=new De,l=new ll({depthPacking:jm}),u=new hl,h={},d=e.maxTextureSize,f={[Mi]:fn,[fn]:Mi,[Rn]:Rn},p=new Ti({defines:{VSM_SAMPLES:8},uniforms:{shadow_pass:{value:null},resolution:{value:new me},radius:{value:4}},vertexShader:_E,fragmentShader:vE}),g=p.clone();g.defines.HORIZONTAL_PASS=1;let x=new Ue;x.setAttribute("position",new en(new Float32Array([-1,-1,.5,3,-1,.5,-1,3,.5]),3));let b=new Ie(x,p),y=this;this.enabled=!1,this.autoUpdate=!0,this.needsUpdate=!1,this.type=df;let _=this.type;this.render=function(C,L,I){if(y.enabled===!1||y.autoUpdate===!1&&y.needsUpdate===!1||C.length===0)return;let R=i.getRenderTarget(),P=i.getActiveCubeFace(),B=i.getActiveMipmapLevel(),U=i.state;U.setBlending(lr),U.buffers.depth.getReversed()===!0?U.buffers.color.setClear(0,0,0,0):U.buffers.color.setClear(1,1,1,1),U.buffers.depth.setTest(!0),U.setScissorTest(!1);let G=_!==$i&&this.type===$i,W=_===$i&&this.type!==$i;for(let $=0,q=C.length;$<q;$++){let Y=C[$],X=Y.shadow;if(X===void 0){console.warn("THREE.WebGLShadowMap:",Y,"has no shadow.");continue}if(X.autoUpdate===!1&&X.needsUpdate===!1)continue;r.copy(X.mapSize);let j=X.getFrameExtents();if(r.multiply(j),s.copy(X.mapSize),(r.x>d||r.y>d)&&(r.x>d&&(s.x=Math.floor(d/j.x),r.x=s.x*j.x,X.mapSize.x=s.x),r.y>d&&(s.y=Math.floor(d/j.y),r.y=s.y*j.y,X.mapSize.y=s.y)),X.map===null||G===!0||W===!0){let yt=this.type!==$i?{minFilter:Un,magFilter:Un}:{};X.map!==null&&X.map.dispose(),X.map=new Wi(r.x,r.y,yt),X.map.texture.name=Y.name+".shadowMap",X.camera.updateProjectionMatrix()}i.setRenderTarget(X.map),i.clear();let et=X.getViewportCount();for(let yt=0;yt<et;yt++){let Ut=X.getViewport(yt);a.set(s.x*Ut.x,s.y*Ut.y,s.x*Ut.z,s.y*Ut.w),U.viewport(a),X.updateMatrices(Y,yt),n=X.getFrustum(),S(L,I,X.camera,Y,this.type)}X.isPointLightShadow!==!0&&this.type===$i&&w(X,I),X.needsUpdate=!1}_=this.type,y.needsUpdate=!1,i.setRenderTarget(R,P,B)};function w(C,L){let I=t.update(b);p.defines.VSM_SAMPLES!==C.blurSamples&&(p.defines.VSM_SAMPLES=C.blurSamples,g.defines.VSM_SAMPLES=C.blurSamples,p.needsUpdate=!0,g.needsUpdate=!0),C.mapPass===null&&(C.mapPass=new Wi(r.x,r.y)),p.uniforms.shadow_pass.value=C.map.texture,p.uniforms.resolution.value=C.mapSize,p.uniforms.radius.value=C.radius,i.setRenderTarget(C.mapPass),i.clear(),i.renderBufferDirect(L,null,I,p,b,null),g.uniforms.shadow_pass.value=C.mapPass.texture,g.uniforms.resolution.value=C.mapSize,g.uniforms.radius.value=C.radius,i.setRenderTarget(C.map),i.clear(),i.renderBufferDirect(L,null,I,g,b,null)}function E(C,L,I,R){let P=null,B=I.isPointLight===!0?C.customDistanceMaterial:C.customDepthMaterial;if(B!==void 0)P=B;else if(P=I.isPointLight===!0?u:l,i.localClippingEnabled&&L.clipShadows===!0&&Array.isArray(L.clippingPlanes)&&L.clippingPlanes.length!==0||L.displacementMap&&L.displacementScale!==0||L.alphaMap&&L.alphaTest>0||L.map&&L.alphaTest>0||L.alphaToCoverage===!0){let U=P.uuid,G=L.uuid,W=h[U];W===void 0&&(W={},h[U]=W);let $=W[G];$===void 0&&($=P.clone(),W[G]=$,L.addEventListener("dispose",A)),P=$}if(P.visible=L.visible,P.wireframe=L.wireframe,R===$i?P.side=L.shadowSide!==null?L.shadowSide:L.side:P.side=L.shadowSide!==null?L.shadowSide:f[L.side],P.alphaMap=L.alphaMap,P.alphaTest=L.alphaToCoverage===!0?.5:L.alphaTest,P.map=L.map,P.clipShadows=L.clipShadows,P.clippingPlanes=L.clippingPlanes,P.clipIntersection=L.clipIntersection,P.displacementMap=L.displacementMap,P.displacementScale=L.displacementScale,P.displacementBias=L.displacementBias,P.wireframeLinewidth=L.wireframeLinewidth,P.linewidth=L.linewidth,I.isPointLight===!0&&P.isMeshDistanceMaterial===!0){let U=i.properties.get(P);U.light=I}return P}function S(C,L,I,R,P){if(C.visible===!1)return;if(C.layers.test(L.layers)&&(C.isMesh||C.isLine||C.isPoints)&&(C.castShadow||C.receiveShadow&&P===$i)&&(!C.frustumCulled||n.intersectsObject(C))){C.modelViewMatrix.multiplyMatrices(I.matrixWorldInverse,C.matrixWorld);let G=t.update(C),W=C.material;if(Array.isArray(W)){let $=G.groups;for(let q=0,Y=$.length;q<Y;q++){let X=$[q],j=W[X.materialIndex];if(j&&j.visible){let et=E(C,j,R,P);C.onBeforeShadow(i,C,L,I,G,et,X),i.renderBufferDirect(I,null,G,et,C,X),C.onAfterShadow(i,C,L,I,G,et,X)}}}else if(W.visible){let $=E(C,W,R,P);C.onBeforeShadow(i,C,L,I,G,$,null),i.renderBufferDirect(I,null,G,$,C,null),C.onAfterShadow(i,C,L,I,G,$,null)}}let U=C.children;for(let G=0,W=U.length;G<W;G++)S(U[G],L,I,R,P)}function A(C){C.target.removeEventListener("dispose",A);for(let I in h){let R=h[I],P=C.target.uuid;P in R&&(R[P].dispose(),delete R[P])}}}var xE={[Sl]:Ml,[wl]:Al,[El]:Cl,[as]:Tl,[Ml]:Sl,[Al]:wl,[Cl]:El,[Tl]:as};function bE(i,t){function e(){let Z=!1,Pt=new De,Lt=null,Yt=new De(0,0,0,0);return{setMask:function(At){Lt!==At&&!Z&&(i.colorMask(At,At,At,At),Lt=At)},setLocked:function(At){Z=At},setClear:function(At,xt,$t,ct,gt){gt===!0&&(At*=ct,xt*=ct,$t*=ct),Pt.set(At,xt,$t,ct),Yt.equals(Pt)===!1&&(i.clearColor(At,xt,$t,ct),Yt.copy(Pt))},reset:function(){Z=!1,Lt=null,Yt.set(-1,0,0,0)}}}function n(){let Z=!1,Pt=!1,Lt=null,Yt=null,At=null;return{setReversed:function(xt){if(Pt!==xt){let $t=t.get("EXT_clip_control");xt?$t.clipControlEXT($t.LOWER_LEFT_EXT,$t.ZERO_TO_ONE_EXT):$t.clipControlEXT($t.LOWER_LEFT_EXT,$t.NEGATIVE_ONE_TO_ONE_EXT),Pt=xt;let ct=At;At=null,this.setClear(ct)}},getReversed:function(){return Pt},setTest:function(xt){xt?ot(i.DEPTH_TEST):ft(i.DEPTH_TEST)},setMask:function(xt){Lt!==xt&&!Z&&(i.depthMask(xt),Lt=xt)},setFunc:function(xt){if(Pt&&(xt=xE[xt]),Yt!==xt){switch(xt){case Sl:i.depthFunc(i.NEVER);break;case Ml:i.depthFunc(i.ALWAYS);break;case wl:i.depthFunc(i.LESS);break;case as:i.depthFunc(i.LEQUAL);break;case El:i.depthFunc(i.EQUAL);break;case Tl:i.depthFunc(i.GEQUAL);break;case Al:i.depthFunc(i.GREATER);break;case Cl:i.depthFunc(i.NOTEQUAL);break;default:i.depthFunc(i.LEQUAL)}Yt=xt}},setLocked:function(xt){Z=xt},setClear:function(xt){At!==xt&&(Pt&&(xt=1-xt),i.clearDepth(xt),At=xt)},reset:function(){Z=!1,Lt=null,Yt=null,At=null,Pt=!1}}}function r(){let Z=!1,Pt=null,Lt=null,Yt=null,At=null,xt=null,$t=null,ct=null,gt=null;return{setTest:function(ye){Z||(ye?ot(i.STENCIL_TEST):ft(i.STENCIL_TEST))},setMask:function(ye){Pt!==ye&&!Z&&(i.stencilMask(ye),Pt=ye)},setFunc:function(ye,Zn,rn){(Lt!==ye||Yt!==Zn||At!==rn)&&(i.stencilFunc(ye,Zn,rn),Lt=ye,Yt=Zn,At=rn)},setOp:function(ye,Zn,rn){(xt!==ye||$t!==Zn||ct!==rn)&&(i.stencilOp(ye,Zn,rn),xt=ye,$t=Zn,ct=rn)},setLocked:function(ye){Z=ye},setClear:function(ye){gt!==ye&&(i.clearStencil(ye),gt=ye)},reset:function(){Z=!1,Pt=null,Lt=null,Yt=null,At=null,xt=null,$t=null,ct=null,gt=null}}}let s=new e,a=new n,l=new r,u=new WeakMap,h=new WeakMap,d={},f={},p=new WeakMap,g=[],x=null,b=!1,y=null,_=null,w=null,E=null,S=null,A=null,C=null,L=new qt(0,0,0),I=0,R=!1,P=null,B=null,U=null,G=null,W=null,$=i.getParameter(i.MAX_COMBINED_TEXTURE_IMAGE_UNITS),q=!1,Y=0,X=i.getParameter(i.VERSION);X.indexOf("WebGL")!==-1?(Y=parseFloat(/^WebGL (\d)/.exec(X)[1]),q=Y>=1):X.indexOf("OpenGL ES")!==-1&&(Y=parseFloat(/^OpenGL ES (\d)/.exec(X)[1]),q=Y>=2);let j=null,et={},yt=i.getParameter(i.SCISSOR_BOX),Ut=i.getParameter(i.VIEWPORT),pt=new De().fromArray(yt),It=new De().fromArray(Ut);function Ot(Z,Pt,Lt,Yt){let At=new Uint8Array(4),xt=i.createTexture();i.bindTexture(Z,xt),i.texParameteri(Z,i.TEXTURE_MIN_FILTER,i.NEAREST),i.texParameteri(Z,i.TEXTURE_MAG_FILTER,i.NEAREST);for(let $t=0;$t<Lt;$t++)Z===i.TEXTURE_3D||Z===i.TEXTURE_2D_ARRAY?i.texImage3D(Pt,0,i.RGBA,1,1,Yt,0,i.RGBA,i.UNSIGNED_BYTE,At):i.texImage2D(Pt+$t,0,i.RGBA,1,1,0,i.RGBA,i.UNSIGNED_BYTE,At);return xt}let it={};it[i.TEXTURE_2D]=Ot(i.TEXTURE_2D,i.TEXTURE_2D,1),it[i.TEXTURE_CUBE_MAP]=Ot(i.TEXTURE_CUBE_MAP,i.TEXTURE_CUBE_MAP_POSITIVE_X,6),it[i.TEXTURE_2D_ARRAY]=Ot(i.TEXTURE_2D_ARRAY,i.TEXTURE_2D_ARRAY,1,1),it[i.TEXTURE_3D]=Ot(i.TEXTURE_3D,i.TEXTURE_3D,1,1),s.setClear(0,0,0,1),a.setClear(1),l.setClear(0),ot(i.DEPTH_TEST),a.setFunc(as),Zt(!1),Ht(ff),ot(i.CULL_FACE),ae(lr);function ot(Z){d[Z]!==!0&&(i.enable(Z),d[Z]=!0)}function ft(Z){d[Z]!==!1&&(i.disable(Z),d[Z]=!1)}function kt(Z,Pt){return f[Z]!==Pt?(i.bindFramebuffer(Z,Pt),f[Z]=Pt,Z===i.DRAW_FRAMEBUFFER&&(f[i.FRAMEBUFFER]=Pt),Z===i.FRAMEBUFFER&&(f[i.DRAW_FRAMEBUFFER]=Pt),!0):!1}function Mt(Z,Pt){let Lt=g,Yt=!1;if(Z){Lt=p.get(Pt),Lt===void 0&&(Lt=[],p.set(Pt,Lt));let At=Z.textures;if(Lt.length!==At.length||Lt[0]!==i.COLOR_ATTACHMENT0){for(let xt=0,$t=At.length;xt<$t;xt++)Lt[xt]=i.COLOR_ATTACHMENT0+xt;Lt.length=At.length,Yt=!0}}else Lt[0]!==i.BACK&&(Lt[0]=i.BACK,Yt=!0);Yt&&i.drawBuffers(Lt)}function dt(Z){return x!==Z?(i.useProgram(Z),x=Z,!0):!1}let Dt={[Er]:i.FUNC_ADD,[bm]:i.FUNC_SUBTRACT,[Sm]:i.FUNC_REVERSE_SUBTRACT};Dt[Mm]=i.MIN,Dt[wm]=i.MAX;let H={[Em]:i.ZERO,[Tm]:i.ONE,[Am]:i.SRC_COLOR,[Yc]:i.SRC_ALPHA,[Fm]:i.SRC_ALPHA_SATURATE,[Im]:i.DST_COLOR,[Rm]:i.DST_ALPHA,[Cm]:i.ONE_MINUS_SRC_COLOR,[jc]:i.ONE_MINUS_SRC_ALPHA,[Dm]:i.ONE_MINUS_DST_COLOR,[Pm]:i.ONE_MINUS_DST_ALPHA,[Lm]:i.CONSTANT_COLOR,[Um]:i.ONE_MINUS_CONSTANT_COLOR,[Nm]:i.CONSTANT_ALPHA,[Om]:i.ONE_MINUS_CONSTANT_ALPHA};function ae(Z,Pt,Lt,Yt,At,xt,$t,ct,gt,ye){if(Z===lr){b===!0&&(ft(i.BLEND),b=!1);return}if(b===!1&&(ot(i.BLEND),b=!0),Z!==xm){if(Z!==y||ye!==R){if((_!==Er||S!==Er)&&(i.blendEquation(i.FUNC_ADD),_=Er,S=Er),ye)switch(Z){case os:i.blendFuncSeparate(i.ONE,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case pf:i.blendFunc(i.ONE,i.ONE);break;case mf:i.blendFuncSeparate(i.ZERO,i.ONE_MINUS_SRC_COLOR,i.ZERO,i.ONE);break;case gf:i.blendFuncSeparate(i.DST_COLOR,i.ONE_MINUS_SRC_ALPHA,i.ZERO,i.ONE);break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}else switch(Z){case os:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case pf:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE,i.ONE,i.ONE);break;case mf:console.error("THREE.WebGLState: SubtractiveBlending requires material.premultipliedAlpha = true");break;case gf:console.error("THREE.WebGLState: MultiplyBlending requires material.premultipliedAlpha = true");break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}w=null,E=null,A=null,C=null,L.set(0,0,0),I=0,y=Z,R=ye}return}At=At||Pt,xt=xt||Lt,$t=$t||Yt,(Pt!==_||At!==S)&&(i.blendEquationSeparate(Dt[Pt],Dt[At]),_=Pt,S=At),(Lt!==w||Yt!==E||xt!==A||$t!==C)&&(i.blendFuncSeparate(H[Lt],H[Yt],H[xt],H[$t]),w=Lt,E=Yt,A=xt,C=$t),(ct.equals(L)===!1||gt!==I)&&(i.blendColor(ct.r,ct.g,ct.b,gt),L.copy(ct),I=gt),y=Z,R=!1}function Xt(Z,Pt){Z.side===Rn?ft(i.CULL_FACE):ot(i.CULL_FACE);let Lt=Z.side===fn;Pt&&(Lt=!Lt),Zt(Lt),Z.blending===os&&Z.transparent===!1?ae(lr):ae(Z.blending,Z.blendEquation,Z.blendSrc,Z.blendDst,Z.blendEquationAlpha,Z.blendSrcAlpha,Z.blendDstAlpha,Z.blendColor,Z.blendAlpha,Z.premultipliedAlpha),a.setFunc(Z.depthFunc),a.setTest(Z.depthTest),a.setMask(Z.depthWrite),s.setMask(Z.colorWrite);let Yt=Z.stencilWrite;l.setTest(Yt),Yt&&(l.setMask(Z.stencilWriteMask),l.setFunc(Z.stencilFunc,Z.stencilRef,Z.stencilFuncMask),l.setOp(Z.stencilFail,Z.stencilZFail,Z.stencilZPass)),ht(Z.polygonOffset,Z.polygonOffsetFactor,Z.polygonOffsetUnits),Z.alphaToCoverage===!0?ot(i.SAMPLE_ALPHA_TO_COVERAGE):ft(i.SAMPLE_ALPHA_TO_COVERAGE)}function Zt(Z){P!==Z&&(Z?i.frontFace(i.CW):i.frontFace(i.CCW),P=Z)}function Ht(Z){Z!==_m?(ot(i.CULL_FACE),Z!==B&&(Z===ff?i.cullFace(i.BACK):Z===vm?i.cullFace(i.FRONT):i.cullFace(i.FRONT_AND_BACK))):ft(i.CULL_FACE),B=Z}function fe(Z){Z!==U&&(q&&i.lineWidth(Z),U=Z)}function ht(Z,Pt,Lt){Z?(ot(i.POLYGON_OFFSET_FILL),(G!==Pt||W!==Lt)&&(i.polygonOffset(Pt,Lt),G=Pt,W=Lt)):ft(i.POLYGON_OFFSET_FILL)}function Ft(Z){Z?ot(i.SCISSOR_TEST):ft(i.SCISSOR_TEST)}function de(Z){Z===void 0&&(Z=i.TEXTURE0+$-1),j!==Z&&(i.activeTexture(Z),j=Z)}function ne(Z,Pt,Lt){Lt===void 0&&(j===null?Lt=i.TEXTURE0+$-1:Lt=j);let Yt=et[Lt];Yt===void 0&&(Yt={type:void 0,texture:void 0},et[Lt]=Yt),(Yt.type!==Z||Yt.texture!==Pt)&&(j!==Lt&&(i.activeTexture(Lt),j=Lt),i.bindTexture(Z,Pt||it[Z]),Yt.type=Z,Yt.texture=Pt)}function z(){let Z=et[j];Z!==void 0&&Z.type!==void 0&&(i.bindTexture(Z.type,null),Z.type=void 0,Z.texture=void 0)}function N(){try{i.compressedTexImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Q(){try{i.compressedTexImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function mt(){try{i.texSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function bt(){try{i.texSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function at(){try{i.compressedTexSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Gt(){try{i.compressedTexSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Rt(){try{i.texStorage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Kt(){try{i.texStorage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Qt(){try{i.texImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Et(){try{i.texImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Bt(Z){pt.equals(Z)===!1&&(i.scissor(Z.x,Z.y,Z.z,Z.w),pt.copy(Z))}function ue(Z){It.equals(Z)===!1&&(i.viewport(Z.x,Z.y,Z.z,Z.w),It.copy(Z))}function te(Z,Pt){let Lt=h.get(Pt);Lt===void 0&&(Lt=new WeakMap,h.set(Pt,Lt));let Yt=Lt.get(Z);Yt===void 0&&(Yt=i.getUniformBlockIndex(Pt,Z.name),Lt.set(Z,Yt))}function zt(Z,Pt){let Yt=h.get(Pt).get(Z);u.get(Pt)!==Yt&&(i.uniformBlockBinding(Pt,Yt,Z.__bindingPointIndex),u.set(Pt,Yt))}function ge(){i.disable(i.BLEND),i.disable(i.CULL_FACE),i.disable(i.DEPTH_TEST),i.disable(i.POLYGON_OFFSET_FILL),i.disable(i.SCISSOR_TEST),i.disable(i.STENCIL_TEST),i.disable(i.SAMPLE_ALPHA_TO_COVERAGE),i.blendEquation(i.FUNC_ADD),i.blendFunc(i.ONE,i.ZERO),i.blendFuncSeparate(i.ONE,i.ZERO,i.ONE,i.ZERO),i.blendColor(0,0,0,0),i.colorMask(!0,!0,!0,!0),i.clearColor(0,0,0,0),i.depthMask(!0),i.depthFunc(i.LESS),a.setReversed(!1),i.clearDepth(1),i.stencilMask(4294967295),i.stencilFunc(i.ALWAYS,0,4294967295),i.stencilOp(i.KEEP,i.KEEP,i.KEEP),i.clearStencil(0),i.cullFace(i.BACK),i.frontFace(i.CCW),i.polygonOffset(0,0),i.activeTexture(i.TEXTURE0),i.bindFramebuffer(i.FRAMEBUFFER,null),i.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),i.bindFramebuffer(i.READ_FRAMEBUFFER,null),i.useProgram(null),i.lineWidth(1),i.scissor(0,0,i.canvas.width,i.canvas.height),i.viewport(0,0,i.canvas.width,i.canvas.height),d={},j=null,et={},f={},p=new WeakMap,g=[],x=null,b=!1,y=null,_=null,w=null,E=null,S=null,A=null,C=null,L=new qt(0,0,0),I=0,R=!1,P=null,B=null,U=null,G=null,W=null,pt.set(0,0,i.canvas.width,i.canvas.height),It.set(0,0,i.canvas.width,i.canvas.height),s.reset(),a.reset(),l.reset()}return{buffers:{color:s,depth:a,stencil:l},enable:ot,disable:ft,bindFramebuffer:kt,drawBuffers:Mt,useProgram:dt,setBlending:ae,setMaterial:Xt,setFlipSided:Zt,setCullFace:Ht,setLineWidth:fe,setPolygonOffset:ht,setScissorTest:Ft,activeTexture:de,bindTexture:ne,unbindTexture:z,compressedTexImage2D:N,compressedTexImage3D:Q,texImage2D:Qt,texImage3D:Et,updateUBOMapping:te,uniformBlockBinding:zt,texStorage2D:Rt,texStorage3D:Kt,texSubImage2D:mt,texSubImage3D:bt,compressedTexSubImage2D:at,compressedTexSubImage3D:Gt,scissor:Bt,viewport:ue,reset:ge}}function SE(i,t,e,n,r,s,a){let l=t.has("WEBGL_multisampled_render_to_texture")?t.get("WEBGL_multisampled_render_to_texture"):null,u=typeof navigator>"u"?!1:/OculusBrowser/g.test(navigator.userAgent),h=new me,d=new WeakMap,f,p=new WeakMap,g=!1;try{g=typeof OffscreenCanvas<"u"&&new OffscreenCanvas(1,1).getContext("2d")!==null}catch{}function x(z,N){return g?new OffscreenCanvas(z,N):Ko("canvas")}function b(z,N,Q){let mt=1,bt=ne(z);if((bt.width>Q||bt.height>Q)&&(mt=Q/Math.max(bt.width,bt.height)),mt<1)if(typeof HTMLImageElement<"u"&&z instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&z instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&z instanceof ImageBitmap||typeof VideoFrame<"u"&&z instanceof VideoFrame){let at=Math.floor(mt*bt.width),Gt=Math.floor(mt*bt.height);f===void 0&&(f=x(at,Gt));let Rt=N?x(at,Gt):f;return Rt.width=at,Rt.height=Gt,Rt.getContext("2d").drawImage(z,0,0,at,Gt),console.warn("THREE.WebGLRenderer: Texture has been resized from ("+bt.width+"x"+bt.height+") to ("+at+"x"+Gt+")."),Rt}else return"data"in z&&console.warn("THREE.WebGLRenderer: Image in DataTexture is too big ("+bt.width+"x"+bt.height+")."),z;return z}function y(z){return z.generateMipmaps}function _(z){i.generateMipmap(z)}function w(z){return z.isWebGLCubeRenderTarget?i.TEXTURE_CUBE_MAP:z.isWebGL3DRenderTarget?i.TEXTURE_3D:z.isWebGLArrayRenderTarget||z.isCompressedArrayTexture?i.TEXTURE_2D_ARRAY:i.TEXTURE_2D}function E(z,N,Q,mt,bt=!1){if(z!==null){if(i[z]!==void 0)return i[z];console.warn("THREE.WebGLRenderer: Attempt to use non-existing WebGL internal format '"+z+"'")}let at=N;if(N===i.RED&&(Q===i.FLOAT&&(at=i.R32F),Q===i.HALF_FLOAT&&(at=i.R16F),Q===i.UNSIGNED_BYTE&&(at=i.R8)),N===i.RED_INTEGER&&(Q===i.UNSIGNED_BYTE&&(at=i.R8UI),Q===i.UNSIGNED_SHORT&&(at=i.R16UI),Q===i.UNSIGNED_INT&&(at=i.R32UI),Q===i.BYTE&&(at=i.R8I),Q===i.SHORT&&(at=i.R16I),Q===i.INT&&(at=i.R32I)),N===i.RG&&(Q===i.FLOAT&&(at=i.RG32F),Q===i.HALF_FLOAT&&(at=i.RG16F),Q===i.UNSIGNED_BYTE&&(at=i.RG8)),N===i.RG_INTEGER&&(Q===i.UNSIGNED_BYTE&&(at=i.RG8UI),Q===i.UNSIGNED_SHORT&&(at=i.RG16UI),Q===i.UNSIGNED_INT&&(at=i.RG32UI),Q===i.BYTE&&(at=i.RG8I),Q===i.SHORT&&(at=i.RG16I),Q===i.INT&&(at=i.RG32I)),N===i.RGB_INTEGER&&(Q===i.UNSIGNED_BYTE&&(at=i.RGB8UI),Q===i.UNSIGNED_SHORT&&(at=i.RGB16UI),Q===i.UNSIGNED_INT&&(at=i.RGB32UI),Q===i.BYTE&&(at=i.RGB8I),Q===i.SHORT&&(at=i.RGB16I),Q===i.INT&&(at=i.RGB32I)),N===i.RGBA_INTEGER&&(Q===i.UNSIGNED_BYTE&&(at=i.RGBA8UI),Q===i.UNSIGNED_SHORT&&(at=i.RGBA16UI),Q===i.UNSIGNED_INT&&(at=i.RGBA32UI),Q===i.BYTE&&(at=i.RGBA8I),Q===i.SHORT&&(at=i.RGBA16I),Q===i.INT&&(at=i.RGBA32I)),N===i.RGB&&(Q===i.UNSIGNED_INT_5_9_9_9_REV&&(at=i.RGB9_E5),Q===i.UNSIGNED_INT_10F_11F_11F_REV&&(at=i.R11F_G11F_B10F)),N===i.RGBA){let Gt=bt?Zo:Ae.getTransfer(mt);Q===i.FLOAT&&(at=i.RGBA32F),Q===i.HALF_FLOAT&&(at=i.RGBA16F),Q===i.UNSIGNED_BYTE&&(at=Gt===Fe?i.SRGB8_ALPHA8:i.RGBA8),Q===i.UNSIGNED_SHORT_4_4_4_4&&(at=i.RGBA4),Q===i.UNSIGNED_SHORT_5_5_5_1&&(at=i.RGB5_A1)}return(at===i.R16F||at===i.R32F||at===i.RG16F||at===i.RG32F||at===i.RGBA16F||at===i.RGBA32F)&&t.get("EXT_color_buffer_float"),at}function S(z,N){let Q;return z?N===null||N===Ir||N===so?Q=i.DEPTH24_STENCIL8:N===Ri?Q=i.DEPTH32F_STENCIL8:N===io&&(Q=i.DEPTH24_STENCIL8,console.warn("DepthTexture: 16 bit depth attachment is not supported with stencil. Using 24-bit attachment.")):N===null||N===Ir||N===so?Q=i.DEPTH_COMPONENT24:N===Ri?Q=i.DEPTH_COMPONENT32F:N===io&&(Q=i.DEPTH_COMPONENT16),Q}function A(z,N){return y(z)===!0||z.isFramebufferTexture&&z.minFilter!==Un&&z.minFilter!==Tn?Math.log2(Math.max(N.width,N.height))+1:z.mipmaps!==void 0&&z.mipmaps.length>0?z.mipmaps.length:z.isCompressedTexture&&Array.isArray(z.image)?N.mipmaps.length:1}function C(z){let N=z.target;N.removeEventListener("dispose",C),I(N),N.isVideoTexture&&d.delete(N)}function L(z){let N=z.target;N.removeEventListener("dispose",L),P(N)}function I(z){let N=n.get(z);if(N.__webglInit===void 0)return;let Q=z.source,mt=p.get(Q);if(mt){let bt=mt[N.__cacheKey];bt.usedTimes--,bt.usedTimes===0&&R(z),Object.keys(mt).length===0&&p.delete(Q)}n.remove(z)}function R(z){let N=n.get(z);i.deleteTexture(N.__webglTexture);let Q=z.source,mt=p.get(Q);delete mt[N.__cacheKey],a.memory.textures--}function P(z){let N=n.get(z);if(z.depthTexture&&(z.depthTexture.dispose(),n.remove(z.depthTexture)),z.isWebGLCubeRenderTarget)for(let mt=0;mt<6;mt++){if(Array.isArray(N.__webglFramebuffer[mt]))for(let bt=0;bt<N.__webglFramebuffer[mt].length;bt++)i.deleteFramebuffer(N.__webglFramebuffer[mt][bt]);else i.deleteFramebuffer(N.__webglFramebuffer[mt]);N.__webglDepthbuffer&&i.deleteRenderbuffer(N.__webglDepthbuffer[mt])}else{if(Array.isArray(N.__webglFramebuffer))for(let mt=0;mt<N.__webglFramebuffer.length;mt++)i.deleteFramebuffer(N.__webglFramebuffer[mt]);else i.deleteFramebuffer(N.__webglFramebuffer);if(N.__webglDepthbuffer&&i.deleteRenderbuffer(N.__webglDepthbuffer),N.__webglMultisampledFramebuffer&&i.deleteFramebuffer(N.__webglMultisampledFramebuffer),N.__webglColorRenderbuffer)for(let mt=0;mt<N.__webglColorRenderbuffer.length;mt++)N.__webglColorRenderbuffer[mt]&&i.deleteRenderbuffer(N.__webglColorRenderbuffer[mt]);N.__webglDepthRenderbuffer&&i.deleteRenderbuffer(N.__webglDepthRenderbuffer)}let Q=z.textures;for(let mt=0,bt=Q.length;mt<bt;mt++){let at=n.get(Q[mt]);at.__webglTexture&&(i.deleteTexture(at.__webglTexture),a.memory.textures--),n.remove(Q[mt])}n.remove(z)}let B=0;function U(){B=0}function G(){let z=B;return z>=r.maxTextures&&console.warn("THREE.WebGLTextures: Trying to use "+z+" texture units while this GPU supports only "+r.maxTextures),B+=1,z}function W(z){let N=[];return N.push(z.wrapS),N.push(z.wrapT),N.push(z.wrapR||0),N.push(z.magFilter),N.push(z.minFilter),N.push(z.anisotropy),N.push(z.internalFormat),N.push(z.format),N.push(z.type),N.push(z.generateMipmaps),N.push(z.premultiplyAlpha),N.push(z.flipY),N.push(z.unpackAlignment),N.push(z.colorSpace),N.join()}function $(z,N){let Q=n.get(z);if(z.isVideoTexture&&Ft(z),z.isRenderTargetTexture===!1&&z.isExternalTexture!==!0&&z.version>0&&Q.__version!==z.version){let mt=z.image;if(mt===null)console.warn("THREE.WebGLRenderer: Texture marked for update but no image data found.");else if(mt.complete===!1)console.warn("THREE.WebGLRenderer: Texture marked for update but image is incomplete");else{it(Q,z,N);return}}else z.isExternalTexture&&(Q.__webglTexture=z.sourceTexture?z.sourceTexture:null);e.bindTexture(i.TEXTURE_2D,Q.__webglTexture,i.TEXTURE0+N)}function q(z,N){let Q=n.get(z);if(z.isRenderTargetTexture===!1&&z.version>0&&Q.__version!==z.version){it(Q,z,N);return}e.bindTexture(i.TEXTURE_2D_ARRAY,Q.__webglTexture,i.TEXTURE0+N)}function Y(z,N){let Q=n.get(z);if(z.isRenderTargetTexture===!1&&z.version>0&&Q.__version!==z.version){it(Q,z,N);return}e.bindTexture(i.TEXTURE_3D,Q.__webglTexture,i.TEXTURE0+N)}function X(z,N){let Q=n.get(z);if(z.version>0&&Q.__version!==z.version){ot(Q,z,N);return}e.bindTexture(i.TEXTURE_CUBE_MAP,Q.__webglTexture,i.TEXTURE0+N)}let j={[Tr]:i.REPEAT,[wr]:i.CLAMP_TO_EDGE,[Zc]:i.MIRRORED_REPEAT},et={[Un]:i.NEAREST,[$m]:i.NEAREST_MIPMAP_NEAREST,[Sa]:i.NEAREST_MIPMAP_LINEAR,[Tn]:i.LINEAR,[Dl]:i.LINEAR_MIPMAP_NEAREST,[oi]:i.LINEAR_MIPMAP_LINEAR},yt={[Jm]:i.NEVER,[ig]:i.ALWAYS,[Km]:i.LESS,[Ef]:i.LEQUAL,[Qm]:i.EQUAL,[ng]:i.GEQUAL,[tg]:i.GREATER,[eg]:i.NOTEQUAL};function Ut(z,N){if(N.type===Ri&&t.has("OES_texture_float_linear")===!1&&(N.magFilter===Tn||N.magFilter===Dl||N.magFilter===Sa||N.magFilter===oi||N.minFilter===Tn||N.minFilter===Dl||N.minFilter===Sa||N.minFilter===oi)&&console.warn("THREE.WebGLRenderer: Unable to use linear filtering with floating point textures. OES_texture_float_linear not supported on this device."),i.texParameteri(z,i.TEXTURE_WRAP_S,j[N.wrapS]),i.texParameteri(z,i.TEXTURE_WRAP_T,j[N.wrapT]),(z===i.TEXTURE_3D||z===i.TEXTURE_2D_ARRAY)&&i.texParameteri(z,i.TEXTURE_WRAP_R,j[N.wrapR]),i.texParameteri(z,i.TEXTURE_MAG_FILTER,et[N.magFilter]),i.texParameteri(z,i.TEXTURE_MIN_FILTER,et[N.minFilter]),N.compareFunction&&(i.texParameteri(z,i.TEXTURE_COMPARE_MODE,i.COMPARE_REF_TO_TEXTURE),i.texParameteri(z,i.TEXTURE_COMPARE_FUNC,yt[N.compareFunction])),t.has("EXT_texture_filter_anisotropic")===!0){if(N.magFilter===Un||N.minFilter!==Sa&&N.minFilter!==oi||N.type===Ri&&t.has("OES_texture_float_linear")===!1)return;if(N.anisotropy>1||n.get(N).__currentAnisotropy){let Q=t.get("EXT_texture_filter_anisotropic");i.texParameterf(z,Q.TEXTURE_MAX_ANISOTROPY_EXT,Math.min(N.anisotropy,r.getMaxAnisotropy())),n.get(N).__currentAnisotropy=N.anisotropy}}}function pt(z,N){let Q=!1;z.__webglInit===void 0&&(z.__webglInit=!0,N.addEventListener("dispose",C));let mt=N.source,bt=p.get(mt);bt===void 0&&(bt={},p.set(mt,bt));let at=W(N);if(at!==z.__cacheKey){bt[at]===void 0&&(bt[at]={texture:i.createTexture(),usedTimes:0},a.memory.textures++,Q=!0),bt[at].usedTimes++;let Gt=bt[z.__cacheKey];Gt!==void 0&&(bt[z.__cacheKey].usedTimes--,Gt.usedTimes===0&&R(N)),z.__cacheKey=at,z.__webglTexture=bt[at].texture}return Q}function It(z,N,Q){return Math.floor(Math.floor(z/Q)/N)}function Ot(z,N,Q,mt){let at=z.updateRanges;if(at.length===0)e.texSubImage2D(i.TEXTURE_2D,0,0,0,N.width,N.height,Q,mt,N.data);else{at.sort((Et,Bt)=>Et.start-Bt.start);let Gt=0;for(let Et=1;Et<at.length;Et++){let Bt=at[Gt],ue=at[Et],te=Bt.start+Bt.count,zt=It(ue.start,N.width,4),ge=It(Bt.start,N.width,4);ue.start<=te+1&&zt===ge&&It(ue.start+ue.count-1,N.width,4)===zt?Bt.count=Math.max(Bt.count,ue.start+ue.count-Bt.start):(++Gt,at[Gt]=ue)}at.length=Gt+1;let Rt=i.getParameter(i.UNPACK_ROW_LENGTH),Kt=i.getParameter(i.UNPACK_SKIP_PIXELS),Qt=i.getParameter(i.UNPACK_SKIP_ROWS);i.pixelStorei(i.UNPACK_ROW_LENGTH,N.width);for(let Et=0,Bt=at.length;Et<Bt;Et++){let ue=at[Et],te=Math.floor(ue.start/4),zt=Math.ceil(ue.count/4),ge=te%N.width,Z=Math.floor(te/N.width),Pt=zt,Lt=1;i.pixelStorei(i.UNPACK_SKIP_PIXELS,ge),i.pixelStorei(i.UNPACK_SKIP_ROWS,Z),e.texSubImage2D(i.TEXTURE_2D,0,ge,Z,Pt,Lt,Q,mt,N.data)}z.clearUpdateRanges(),i.pixelStorei(i.UNPACK_ROW_LENGTH,Rt),i.pixelStorei(i.UNPACK_SKIP_PIXELS,Kt),i.pixelStorei(i.UNPACK_SKIP_ROWS,Qt)}}function it(z,N,Q){let mt=i.TEXTURE_2D;(N.isDataArrayTexture||N.isCompressedArrayTexture)&&(mt=i.TEXTURE_2D_ARRAY),N.isData3DTexture&&(mt=i.TEXTURE_3D);let bt=pt(z,N),at=N.source;e.bindTexture(mt,z.__webglTexture,i.TEXTURE0+Q);let Gt=n.get(at);if(at.version!==Gt.__version||bt===!0){e.activeTexture(i.TEXTURE0+Q);let Rt=Ae.getPrimaries(Ae.workingColorSpace),Kt=N.colorSpace===ur?null:Ae.getPrimaries(N.colorSpace),Qt=N.colorSpace===ur||Rt===Kt?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,N.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,N.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,N.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,Qt);let Et=b(N.image,!1,r.maxTextureSize);Et=de(N,Et);let Bt=s.convert(N.format,N.colorSpace),ue=s.convert(N.type),te=E(N.internalFormat,Bt,ue,N.colorSpace,N.isVideoTexture);Ut(mt,N);let zt,ge=N.mipmaps,Z=N.isVideoTexture!==!0,Pt=Gt.__version===void 0||bt===!0,Lt=at.dataReady,Yt=A(N,Et);if(N.isDepthTexture)te=S(N.format===oo,N.type),Pt&&(Z?e.texStorage2D(i.TEXTURE_2D,1,te,Et.width,Et.height):e.texImage2D(i.TEXTURE_2D,0,te,Et.width,Et.height,0,Bt,ue,null));else if(N.isDataTexture)if(ge.length>0){Z&&Pt&&e.texStorage2D(i.TEXTURE_2D,Yt,te,ge[0].width,ge[0].height);for(let At=0,xt=ge.length;At<xt;At++)zt=ge[At],Z?Lt&&e.texSubImage2D(i.TEXTURE_2D,At,0,0,zt.width,zt.height,Bt,ue,zt.data):e.texImage2D(i.TEXTURE_2D,At,te,zt.width,zt.height,0,Bt,ue,zt.data);N.generateMipmaps=!1}else Z?(Pt&&e.texStorage2D(i.TEXTURE_2D,Yt,te,Et.width,Et.height),Lt&&Ot(N,Et,Bt,ue)):e.texImage2D(i.TEXTURE_2D,0,te,Et.width,Et.height,0,Bt,ue,Et.data);else if(N.isCompressedTexture)if(N.isCompressedArrayTexture){Z&&Pt&&e.texStorage3D(i.TEXTURE_2D_ARRAY,Yt,te,ge[0].width,ge[0].height,Et.depth);for(let At=0,xt=ge.length;At<xt;At++)if(zt=ge[At],N.format!==xn)if(Bt!==null)if(Z){if(Lt)if(N.layerUpdates.size>0){let $t=If(zt.width,zt.height,N.format,N.type);for(let ct of N.layerUpdates){let gt=zt.data.subarray(ct*$t/zt.data.BYTES_PER_ELEMENT,(ct+1)*$t/zt.data.BYTES_PER_ELEMENT);e.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,At,0,0,ct,zt.width,zt.height,1,Bt,gt)}N.clearLayerUpdates()}else e.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,At,0,0,0,zt.width,zt.height,Et.depth,Bt,zt.data)}else e.compressedTexImage3D(i.TEXTURE_2D_ARRAY,At,te,zt.width,zt.height,Et.depth,0,zt.data,0,0);else console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()");else Z?Lt&&e.texSubImage3D(i.TEXTURE_2D_ARRAY,At,0,0,0,zt.width,zt.height,Et.depth,Bt,ue,zt.data):e.texImage3D(i.TEXTURE_2D_ARRAY,At,te,zt.width,zt.height,Et.depth,0,Bt,ue,zt.data)}else{Z&&Pt&&e.texStorage2D(i.TEXTURE_2D,Yt,te,ge[0].width,ge[0].height);for(let At=0,xt=ge.length;At<xt;At++)zt=ge[At],N.format!==xn?Bt!==null?Z?Lt&&e.compressedTexSubImage2D(i.TEXTURE_2D,At,0,0,zt.width,zt.height,Bt,zt.data):e.compressedTexImage2D(i.TEXTURE_2D,At,te,zt.width,zt.height,0,zt.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()"):Z?Lt&&e.texSubImage2D(i.TEXTURE_2D,At,0,0,zt.width,zt.height,Bt,ue,zt.data):e.texImage2D(i.TEXTURE_2D,At,te,zt.width,zt.height,0,Bt,ue,zt.data)}else if(N.isDataArrayTexture)if(Z){if(Pt&&e.texStorage3D(i.TEXTURE_2D_ARRAY,Yt,te,Et.width,Et.height,Et.depth),Lt)if(N.layerUpdates.size>0){let At=If(Et.width,Et.height,N.format,N.type);for(let xt of N.layerUpdates){let $t=Et.data.subarray(xt*At/Et.data.BYTES_PER_ELEMENT,(xt+1)*At/Et.data.BYTES_PER_ELEMENT);e.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,xt,Et.width,Et.height,1,Bt,ue,$t)}N.clearLayerUpdates()}else e.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,0,Et.width,Et.height,Et.depth,Bt,ue,Et.data)}else e.texImage3D(i.TEXTURE_2D_ARRAY,0,te,Et.width,Et.height,Et.depth,0,Bt,ue,Et.data);else if(N.isData3DTexture)Z?(Pt&&e.texStorage3D(i.TEXTURE_3D,Yt,te,Et.width,Et.height,Et.depth),Lt&&e.texSubImage3D(i.TEXTURE_3D,0,0,0,0,Et.width,Et.height,Et.depth,Bt,ue,Et.data)):e.texImage3D(i.TEXTURE_3D,0,te,Et.width,Et.height,Et.depth,0,Bt,ue,Et.data);else if(N.isFramebufferTexture){if(Pt)if(Z)e.texStorage2D(i.TEXTURE_2D,Yt,te,Et.width,Et.height);else{let At=Et.width,xt=Et.height;for(let $t=0;$t<Yt;$t++)e.texImage2D(i.TEXTURE_2D,$t,te,At,xt,0,Bt,ue,null),At>>=1,xt>>=1}}else if(ge.length>0){if(Z&&Pt){let At=ne(ge[0]);e.texStorage2D(i.TEXTURE_2D,Yt,te,At.width,At.height)}for(let At=0,xt=ge.length;At<xt;At++)zt=ge[At],Z?Lt&&e.texSubImage2D(i.TEXTURE_2D,At,0,0,Bt,ue,zt):e.texImage2D(i.TEXTURE_2D,At,te,Bt,ue,zt);N.generateMipmaps=!1}else if(Z){if(Pt){let At=ne(Et);e.texStorage2D(i.TEXTURE_2D,Yt,te,At.width,At.height)}Lt&&e.texSubImage2D(i.TEXTURE_2D,0,0,0,Bt,ue,Et)}else e.texImage2D(i.TEXTURE_2D,0,te,Bt,ue,Et);y(N)&&_(mt),Gt.__version=at.version,N.onUpdate&&N.onUpdate(N)}z.__version=N.version}function ot(z,N,Q){if(N.image.length!==6)return;let mt=pt(z,N),bt=N.source;e.bindTexture(i.TEXTURE_CUBE_MAP,z.__webglTexture,i.TEXTURE0+Q);let at=n.get(bt);if(bt.version!==at.__version||mt===!0){e.activeTexture(i.TEXTURE0+Q);let Gt=Ae.getPrimaries(Ae.workingColorSpace),Rt=N.colorSpace===ur?null:Ae.getPrimaries(N.colorSpace),Kt=N.colorSpace===ur||Gt===Rt?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,N.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,N.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,N.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,Kt);let Qt=N.isCompressedTexture||N.image[0].isCompressedTexture,Et=N.image[0]&&N.image[0].isDataTexture,Bt=[];for(let xt=0;xt<6;xt++)!Qt&&!Et?Bt[xt]=b(N.image[xt],!0,r.maxCubemapSize):Bt[xt]=Et?N.image[xt].image:N.image[xt],Bt[xt]=de(N,Bt[xt]);let ue=Bt[0],te=s.convert(N.format,N.colorSpace),zt=s.convert(N.type),ge=E(N.internalFormat,te,zt,N.colorSpace),Z=N.isVideoTexture!==!0,Pt=at.__version===void 0||mt===!0,Lt=bt.dataReady,Yt=A(N,ue);Ut(i.TEXTURE_CUBE_MAP,N);let At;if(Qt){Z&&Pt&&e.texStorage2D(i.TEXTURE_CUBE_MAP,Yt,ge,ue.width,ue.height);for(let xt=0;xt<6;xt++){At=Bt[xt].mipmaps;for(let $t=0;$t<At.length;$t++){let ct=At[$t];N.format!==xn?te!==null?Z?Lt&&e.compressedTexSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t,0,0,ct.width,ct.height,te,ct.data):e.compressedTexImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t,ge,ct.width,ct.height,0,ct.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .setTextureCube()"):Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t,0,0,ct.width,ct.height,te,zt,ct.data):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t,ge,ct.width,ct.height,0,te,zt,ct.data)}}}else{if(At=N.mipmaps,Z&&Pt){At.length>0&&Yt++;let xt=ne(Bt[0]);e.texStorage2D(i.TEXTURE_CUBE_MAP,Yt,ge,xt.width,xt.height)}for(let xt=0;xt<6;xt++)if(Et){Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,0,0,0,Bt[xt].width,Bt[xt].height,te,zt,Bt[xt].data):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,0,ge,Bt[xt].width,Bt[xt].height,0,te,zt,Bt[xt].data);for(let $t=0;$t<At.length;$t++){let gt=At[$t].image[xt].image;Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t+1,0,0,gt.width,gt.height,te,zt,gt.data):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t+1,ge,gt.width,gt.height,0,te,zt,gt.data)}}else{Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,0,0,0,te,zt,Bt[xt]):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,0,ge,te,zt,Bt[xt]);for(let $t=0;$t<At.length;$t++){let ct=At[$t];Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t+1,0,0,te,zt,ct.image[xt]):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+xt,$t+1,ge,te,zt,ct.image[xt])}}}y(N)&&_(i.TEXTURE_CUBE_MAP),at.__version=bt.version,N.onUpdate&&N.onUpdate(N)}z.__version=N.version}function ft(z,N,Q,mt,bt,at){let Gt=s.convert(Q.format,Q.colorSpace),Rt=s.convert(Q.type),Kt=E(Q.internalFormat,Gt,Rt,Q.colorSpace),Qt=n.get(N),Et=n.get(Q);if(Et.__renderTarget=N,!Qt.__hasExternalTextures){let Bt=Math.max(1,N.width>>at),ue=Math.max(1,N.height>>at);bt===i.TEXTURE_3D||bt===i.TEXTURE_2D_ARRAY?e.texImage3D(bt,at,Kt,Bt,ue,N.depth,0,Gt,Rt,null):e.texImage2D(bt,at,Kt,Bt,ue,0,Gt,Rt,null)}e.bindFramebuffer(i.FRAMEBUFFER,z),ht(N)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,mt,bt,Et.__webglTexture,0,fe(N)):(bt===i.TEXTURE_2D||bt>=i.TEXTURE_CUBE_MAP_POSITIVE_X&&bt<=i.TEXTURE_CUBE_MAP_NEGATIVE_Z)&&i.framebufferTexture2D(i.FRAMEBUFFER,mt,bt,Et.__webglTexture,at),e.bindFramebuffer(i.FRAMEBUFFER,null)}function kt(z,N,Q){if(i.bindRenderbuffer(i.RENDERBUFFER,z),N.depthBuffer){let mt=N.depthTexture,bt=mt&&mt.isDepthTexture?mt.type:null,at=S(N.stencilBuffer,bt),Gt=N.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,Rt=fe(N);ht(N)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Rt,at,N.width,N.height):Q?i.renderbufferStorageMultisample(i.RENDERBUFFER,Rt,at,N.width,N.height):i.renderbufferStorage(i.RENDERBUFFER,at,N.width,N.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,Gt,i.RENDERBUFFER,z)}else{let mt=N.textures;for(let bt=0;bt<mt.length;bt++){let at=mt[bt],Gt=s.convert(at.format,at.colorSpace),Rt=s.convert(at.type),Kt=E(at.internalFormat,Gt,Rt,at.colorSpace),Qt=fe(N);Q&&ht(N)===!1?i.renderbufferStorageMultisample(i.RENDERBUFFER,Qt,Kt,N.width,N.height):ht(N)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Qt,Kt,N.width,N.height):i.renderbufferStorage(i.RENDERBUFFER,Kt,N.width,N.height)}}i.bindRenderbuffer(i.RENDERBUFFER,null)}function Mt(z,N){if(N&&N.isWebGLCubeRenderTarget)throw new Error("Depth Texture with cube render targets is not supported");if(e.bindFramebuffer(i.FRAMEBUFFER,z),!(N.depthTexture&&N.depthTexture.isDepthTexture))throw new Error("renderTarget.depthTexture must be an instance of THREE.DepthTexture");let mt=n.get(N.depthTexture);mt.__renderTarget=N,(!mt.__webglTexture||N.depthTexture.image.width!==N.width||N.depthTexture.image.height!==N.height)&&(N.depthTexture.image.width=N.width,N.depthTexture.image.height=N.height,N.depthTexture.needsUpdate=!0),$(N.depthTexture,0);let bt=mt.__webglTexture,at=fe(N);if(N.depthTexture.format===Zs)ht(N)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,bt,0,at):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,bt,0);else if(N.depthTexture.format===oo)ht(N)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,bt,0,at):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,bt,0);else throw new Error("Unknown depthTexture format")}function dt(z){let N=n.get(z),Q=z.isWebGLCubeRenderTarget===!0;if(N.__boundDepthTexture!==z.depthTexture){let mt=z.depthTexture;if(N.__depthDisposeCallback&&N.__depthDisposeCallback(),mt){let bt=()=>{delete N.__boundDepthTexture,delete N.__depthDisposeCallback,mt.removeEventListener("dispose",bt)};mt.addEventListener("dispose",bt),N.__depthDisposeCallback=bt}N.__boundDepthTexture=mt}if(z.depthTexture&&!N.__autoAllocateDepthBuffer){if(Q)throw new Error("target.depthTexture not supported in Cube render targets");let mt=z.texture.mipmaps;mt&&mt.length>0?Mt(N.__webglFramebuffer[0],z):Mt(N.__webglFramebuffer,z)}else if(Q){N.__webglDepthbuffer=[];for(let mt=0;mt<6;mt++)if(e.bindFramebuffer(i.FRAMEBUFFER,N.__webglFramebuffer[mt]),N.__webglDepthbuffer[mt]===void 0)N.__webglDepthbuffer[mt]=i.createRenderbuffer(),kt(N.__webglDepthbuffer[mt],z,!1);else{let bt=z.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,at=N.__webglDepthbuffer[mt];i.bindRenderbuffer(i.RENDERBUFFER,at),i.framebufferRenderbuffer(i.FRAMEBUFFER,bt,i.RENDERBUFFER,at)}}else{let mt=z.texture.mipmaps;if(mt&&mt.length>0?e.bindFramebuffer(i.FRAMEBUFFER,N.__webglFramebuffer[0]):e.bindFramebuffer(i.FRAMEBUFFER,N.__webglFramebuffer),N.__webglDepthbuffer===void 0)N.__webglDepthbuffer=i.createRenderbuffer(),kt(N.__webglDepthbuffer,z,!1);else{let bt=z.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,at=N.__webglDepthbuffer;i.bindRenderbuffer(i.RENDERBUFFER,at),i.framebufferRenderbuffer(i.FRAMEBUFFER,bt,i.RENDERBUFFER,at)}}e.bindFramebuffer(i.FRAMEBUFFER,null)}function Dt(z,N,Q){let mt=n.get(z);N!==void 0&&ft(mt.__webglFramebuffer,z,z.texture,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,0),Q!==void 0&&dt(z)}function H(z){let N=z.texture,Q=n.get(z),mt=n.get(N);z.addEventListener("dispose",L);let bt=z.textures,at=z.isWebGLCubeRenderTarget===!0,Gt=bt.length>1;if(Gt||(mt.__webglTexture===void 0&&(mt.__webglTexture=i.createTexture()),mt.__version=N.version,a.memory.textures++),at){Q.__webglFramebuffer=[];for(let Rt=0;Rt<6;Rt++)if(N.mipmaps&&N.mipmaps.length>0){Q.__webglFramebuffer[Rt]=[];for(let Kt=0;Kt<N.mipmaps.length;Kt++)Q.__webglFramebuffer[Rt][Kt]=i.createFramebuffer()}else Q.__webglFramebuffer[Rt]=i.createFramebuffer()}else{if(N.mipmaps&&N.mipmaps.length>0){Q.__webglFramebuffer=[];for(let Rt=0;Rt<N.mipmaps.length;Rt++)Q.__webglFramebuffer[Rt]=i.createFramebuffer()}else Q.__webglFramebuffer=i.createFramebuffer();if(Gt)for(let Rt=0,Kt=bt.length;Rt<Kt;Rt++){let Qt=n.get(bt[Rt]);Qt.__webglTexture===void 0&&(Qt.__webglTexture=i.createTexture(),a.memory.textures++)}if(z.samples>0&&ht(z)===!1){Q.__webglMultisampledFramebuffer=i.createFramebuffer(),Q.__webglColorRenderbuffer=[],e.bindFramebuffer(i.FRAMEBUFFER,Q.__webglMultisampledFramebuffer);for(let Rt=0;Rt<bt.length;Rt++){let Kt=bt[Rt];Q.__webglColorRenderbuffer[Rt]=i.createRenderbuffer(),i.bindRenderbuffer(i.RENDERBUFFER,Q.__webglColorRenderbuffer[Rt]);let Qt=s.convert(Kt.format,Kt.colorSpace),Et=s.convert(Kt.type),Bt=E(Kt.internalFormat,Qt,Et,Kt.colorSpace,z.isXRRenderTarget===!0),ue=fe(z);i.renderbufferStorageMultisample(i.RENDERBUFFER,ue,Bt,z.width,z.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Rt,i.RENDERBUFFER,Q.__webglColorRenderbuffer[Rt])}i.bindRenderbuffer(i.RENDERBUFFER,null),z.depthBuffer&&(Q.__webglDepthRenderbuffer=i.createRenderbuffer(),kt(Q.__webglDepthRenderbuffer,z,!0)),e.bindFramebuffer(i.FRAMEBUFFER,null)}}if(at){e.bindTexture(i.TEXTURE_CUBE_MAP,mt.__webglTexture),Ut(i.TEXTURE_CUBE_MAP,N);for(let Rt=0;Rt<6;Rt++)if(N.mipmaps&&N.mipmaps.length>0)for(let Kt=0;Kt<N.mipmaps.length;Kt++)ft(Q.__webglFramebuffer[Rt][Kt],z,N,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Rt,Kt);else ft(Q.__webglFramebuffer[Rt],z,N,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Rt,0);y(N)&&_(i.TEXTURE_CUBE_MAP),e.unbindTexture()}else if(Gt){for(let Rt=0,Kt=bt.length;Rt<Kt;Rt++){let Qt=bt[Rt],Et=n.get(Qt),Bt=i.TEXTURE_2D;(z.isWebGL3DRenderTarget||z.isWebGLArrayRenderTarget)&&(Bt=z.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),e.bindTexture(Bt,Et.__webglTexture),Ut(Bt,Qt),ft(Q.__webglFramebuffer,z,Qt,i.COLOR_ATTACHMENT0+Rt,Bt,0),y(Qt)&&_(Bt)}e.unbindTexture()}else{let Rt=i.TEXTURE_2D;if((z.isWebGL3DRenderTarget||z.isWebGLArrayRenderTarget)&&(Rt=z.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),e.bindTexture(Rt,mt.__webglTexture),Ut(Rt,N),N.mipmaps&&N.mipmaps.length>0)for(let Kt=0;Kt<N.mipmaps.length;Kt++)ft(Q.__webglFramebuffer[Kt],z,N,i.COLOR_ATTACHMENT0,Rt,Kt);else ft(Q.__webglFramebuffer,z,N,i.COLOR_ATTACHMENT0,Rt,0);y(N)&&_(Rt),e.unbindTexture()}z.depthBuffer&&dt(z)}function ae(z){let N=z.textures;for(let Q=0,mt=N.length;Q<mt;Q++){let bt=N[Q];if(y(bt)){let at=w(z),Gt=n.get(bt).__webglTexture;e.bindTexture(at,Gt),_(at),e.unbindTexture()}}}let Xt=[],Zt=[];function Ht(z){if(z.samples>0){if(ht(z)===!1){let N=z.textures,Q=z.width,mt=z.height,bt=i.COLOR_BUFFER_BIT,at=z.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,Gt=n.get(z),Rt=N.length>1;if(Rt)for(let Qt=0;Qt<N.length;Qt++)e.bindFramebuffer(i.FRAMEBUFFER,Gt.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Qt,i.RENDERBUFFER,null),e.bindFramebuffer(i.FRAMEBUFFER,Gt.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Qt,i.TEXTURE_2D,null,0);e.bindFramebuffer(i.READ_FRAMEBUFFER,Gt.__webglMultisampledFramebuffer);let Kt=z.texture.mipmaps;Kt&&Kt.length>0?e.bindFramebuffer(i.DRAW_FRAMEBUFFER,Gt.__webglFramebuffer[0]):e.bindFramebuffer(i.DRAW_FRAMEBUFFER,Gt.__webglFramebuffer);for(let Qt=0;Qt<N.length;Qt++){if(z.resolveDepthBuffer&&(z.depthBuffer&&(bt|=i.DEPTH_BUFFER_BIT),z.stencilBuffer&&z.resolveStencilBuffer&&(bt|=i.STENCIL_BUFFER_BIT)),Rt){i.framebufferRenderbuffer(i.READ_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.RENDERBUFFER,Gt.__webglColorRenderbuffer[Qt]);let Et=n.get(N[Qt]).__webglTexture;i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,Et,0)}i.blitFramebuffer(0,0,Q,mt,0,0,Q,mt,bt,i.NEAREST),u===!0&&(Xt.length=0,Zt.length=0,Xt.push(i.COLOR_ATTACHMENT0+Qt),z.depthBuffer&&z.resolveDepthBuffer===!1&&(Xt.push(at),Zt.push(at),i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,Zt)),i.invalidateFramebuffer(i.READ_FRAMEBUFFER,Xt))}if(e.bindFramebuffer(i.READ_FRAMEBUFFER,null),e.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),Rt)for(let Qt=0;Qt<N.length;Qt++){e.bindFramebuffer(i.FRAMEBUFFER,Gt.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Qt,i.RENDERBUFFER,Gt.__webglColorRenderbuffer[Qt]);let Et=n.get(N[Qt]).__webglTexture;e.bindFramebuffer(i.FRAMEBUFFER,Gt.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Qt,i.TEXTURE_2D,Et,0)}e.bindFramebuffer(i.DRAW_FRAMEBUFFER,Gt.__webglMultisampledFramebuffer)}else if(z.depthBuffer&&z.resolveDepthBuffer===!1&&u){let N=z.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT;i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,[N])}}}function fe(z){return Math.min(r.maxSamples,z.samples)}function ht(z){let N=n.get(z);return z.samples>0&&t.has("WEBGL_multisampled_render_to_texture")===!0&&N.__useRenderToTexture!==!1}function Ft(z){let N=a.render.frame;d.get(z)!==N&&(d.set(z,N),z.update())}function de(z,N){let Q=z.colorSpace,mt=z.format,bt=z.type;return z.isCompressedTexture===!0||z.isVideoTexture===!0||Q!==cs&&Q!==ur&&(Ae.getTransfer(Q)===Fe?(mt!==xn||bt!==Ci)&&console.warn("THREE.WebGLTextures: sRGB encoded textures have to use RGBAFormat and UnsignedByteType."):console.error("THREE.WebGLTextures: Unsupported texture color space:",Q)),N}function ne(z){return typeof HTMLImageElement<"u"&&z instanceof HTMLImageElement?(h.width=z.naturalWidth||z.width,h.height=z.naturalHeight||z.height):typeof VideoFrame<"u"&&z instanceof VideoFrame?(h.width=z.displayWidth,h.height=z.displayHeight):(h.width=z.width,h.height=z.height),h}this.allocateTextureUnit=G,this.resetTextureUnits=U,this.setTexture2D=$,this.setTexture2DArray=q,this.setTexture3D=Y,this.setTextureCube=X,this.rebindTextures=Dt,this.setupRenderTarget=H,this.updateRenderTargetMipmap=ae,this.updateMultisampleRenderTarget=Ht,this.setupDepthRenderbuffer=dt,this.setupFrameBufferTexture=ft,this.useMultisampledRTT=ht}function ME(i,t){function e(n,r=ur){let s,a=Ae.getTransfer(r);if(n===Ci)return i.UNSIGNED_BYTE;if(n===Ll)return i.UNSIGNED_SHORT_4_4_4_4;if(n===Ul)return i.UNSIGNED_SHORT_5_5_5_1;if(n===xf)return i.UNSIGNED_INT_5_9_9_9_REV;if(n===bf)return i.UNSIGNED_INT_10F_11F_11F_REV;if(n===vf)return i.BYTE;if(n===yf)return i.SHORT;if(n===io)return i.UNSIGNED_SHORT;if(n===Fl)return i.INT;if(n===Ir)return i.UNSIGNED_INT;if(n===Ri)return i.FLOAT;if(n===ro)return i.HALF_FLOAT;if(n===Sf)return i.ALPHA;if(n===Mf)return i.RGB;if(n===xn)return i.RGBA;if(n===Zs)return i.DEPTH_COMPONENT;if(n===oo)return i.DEPTH_STENCIL;if(n===Nl)return i.RED;if(n===Ol)return i.RED_INTEGER;if(n===wf)return i.RG;if(n===kl)return i.RG_INTEGER;if(n===Bl)return i.RGBA_INTEGER;if(n===Ma||n===wa||n===Ea||n===Ta)if(a===Fe)if(s=t.get("WEBGL_compressed_texture_s3tc_srgb"),s!==null){if(n===Ma)return s.COMPRESSED_SRGB_S3TC_DXT1_EXT;if(n===wa)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT;if(n===Ea)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT;if(n===Ta)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT}else return null;else if(s=t.get("WEBGL_compressed_texture_s3tc"),s!==null){if(n===Ma)return s.COMPRESSED_RGB_S3TC_DXT1_EXT;if(n===wa)return s.COMPRESSED_RGBA_S3TC_DXT1_EXT;if(n===Ea)return s.COMPRESSED_RGBA_S3TC_DXT3_EXT;if(n===Ta)return s.COMPRESSED_RGBA_S3TC_DXT5_EXT}else return null;if(n===zl||n===Vl||n===Hl||n===Gl)if(s=t.get("WEBGL_compressed_texture_pvrtc"),s!==null){if(n===zl)return s.COMPRESSED_RGB_PVRTC_4BPPV1_IMG;if(n===Vl)return s.COMPRESSED_RGB_PVRTC_2BPPV1_IMG;if(n===Hl)return s.COMPRESSED_RGBA_PVRTC_4BPPV1_IMG;if(n===Gl)return s.COMPRESSED_RGBA_PVRTC_2BPPV1_IMG}else return null;if(n===Wl||n===Xl||n===ql)if(s=t.get("WEBGL_compressed_texture_etc"),s!==null){if(n===Wl||n===Xl)return a===Fe?s.COMPRESSED_SRGB8_ETC2:s.COMPRESSED_RGB8_ETC2;if(n===ql)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ETC2_EAC:s.COMPRESSED_RGBA8_ETC2_EAC}else return null;if(n===$l||n===Yl||n===jl||n===Zl||n===Jl||n===Kl||n===Ql||n===th||n===eh||n===nh||n===ih||n===rh||n===sh||n===oh)if(s=t.get("WEBGL_compressed_texture_astc"),s!==null){if(n===$l)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_4x4_KHR:s.COMPRESSED_RGBA_ASTC_4x4_KHR;if(n===Yl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_5x4_KHR:s.COMPRESSED_RGBA_ASTC_5x4_KHR;if(n===jl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_5x5_KHR:s.COMPRESSED_RGBA_ASTC_5x5_KHR;if(n===Zl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_6x5_KHR:s.COMPRESSED_RGBA_ASTC_6x5_KHR;if(n===Jl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_6x6_KHR:s.COMPRESSED_RGBA_ASTC_6x6_KHR;if(n===Kl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x5_KHR:s.COMPRESSED_RGBA_ASTC_8x5_KHR;if(n===Ql)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x6_KHR:s.COMPRESSED_RGBA_ASTC_8x6_KHR;if(n===th)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x8_KHR:s.COMPRESSED_RGBA_ASTC_8x8_KHR;if(n===eh)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x5_KHR:s.COMPRESSED_RGBA_ASTC_10x5_KHR;if(n===nh)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x6_KHR:s.COMPRESSED_RGBA_ASTC_10x6_KHR;if(n===ih)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x8_KHR:s.COMPRESSED_RGBA_ASTC_10x8_KHR;if(n===rh)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x10_KHR:s.COMPRESSED_RGBA_ASTC_10x10_KHR;if(n===sh)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_12x10_KHR:s.COMPRESSED_RGBA_ASTC_12x10_KHR;if(n===oh)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_12x12_KHR:s.COMPRESSED_RGBA_ASTC_12x12_KHR}else return null;if(n===ah||n===ch||n===lh)if(s=t.get("EXT_texture_compression_bptc"),s!==null){if(n===ah)return a===Fe?s.COMPRESSED_SRGB_ALPHA_BPTC_UNORM_EXT:s.COMPRESSED_RGBA_BPTC_UNORM_EXT;if(n===ch)return s.COMPRESSED_RGB_BPTC_SIGNED_FLOAT_EXT;if(n===lh)return s.COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT_EXT}else return null;if(n===hh||n===uh||n===fh||n===dh)if(s=t.get("EXT_texture_compression_rgtc"),s!==null){if(n===hh)return s.COMPRESSED_RED_RGTC1_EXT;if(n===uh)return s.COMPRESSED_SIGNED_RED_RGTC1_EXT;if(n===fh)return s.COMPRESSED_RED_GREEN_RGTC2_EXT;if(n===dh)return s.COMPRESSED_SIGNED_RED_GREEN_RGTC2_EXT}else return null;return n===so?i.UNSIGNED_INT_24_8:i[n]!==void 0?i[n]:null}return{convert:e}}var wE=`
void main() {

	gl_Position = vec4( position, 1.0 );

}`,EE=`
uniform sampler2DArray depthColor;
uniform float depthWidth;
uniform float depthHeight;

void main() {

	vec2 coord = vec2( gl_FragCoord.x / depthWidth, gl_FragCoord.y / depthHeight );

	if ( coord.x >= 1.0 ) {

		gl_FragDepth = texture( depthColor, vec3( coord.x - 1.0, coord.y, 1 ) ).r;

	} else {

		gl_FragDepth = texture( depthColor, vec3( coord.x, coord.y, 0 ) ).r;

	}

}`,Wf=class{constructor(){this.texture=null,this.mesh=null,this.depthNear=0,this.depthFar=0}init(t,e){if(this.texture===null){let n=new ua(t.texture);(t.depthNear!==e.depthNear||t.depthFar!==e.depthFar)&&(this.depthNear=t.depthNear,this.depthFar=t.depthFar),this.texture=n}}getMesh(t){if(this.texture!==null&&this.mesh===null){let e=t.cameras[0].viewport,n=new Ti({vertexShader:wE,fragmentShader:EE,uniforms:{depthColor:{value:this.texture},depthWidth:{value:e.z},depthHeight:{value:e.w}}});this.mesh=new Ie(new Ai(20,20),n)}return this.mesh}reset(){this.texture=null,this.mesh=null}getDepthTexture(){return this.texture}},Xf=class extends cr{constructor(t,e){super();let n=this,r=null,s=1,a=null,l="local-floor",u=1,h=null,d=null,f=null,p=null,g=null,x=null,b=typeof XRWebGLBinding<"u",y=new Wf,_={},w=e.getContextAttributes(),E=null,S=null,A=[],C=[],L=new me,I=null,R=new En;R.viewport=new De;let P=new En;P.viewport=new De;let B=[R,P],U=new bl,G=null,W=null;this.cameraAutoUpdate=!0,this.enabled=!1,this.isPresenting=!1,this.getController=function(it){let ot=A[it];return ot===void 0&&(ot=new to,A[it]=ot),ot.getTargetRaySpace()},this.getControllerGrip=function(it){let ot=A[it];return ot===void 0&&(ot=new to,A[it]=ot),ot.getGripSpace()},this.getHand=function(it){let ot=A[it];return ot===void 0&&(ot=new to,A[it]=ot),ot.getHandSpace()};function $(it){let ot=C.indexOf(it.inputSource);if(ot===-1)return;let ft=A[ot];ft!==void 0&&(ft.update(it.inputSource,it.frame,h||a),ft.dispatchEvent({type:it.type,data:it.inputSource}))}function q(){r.removeEventListener("select",$),r.removeEventListener("selectstart",$),r.removeEventListener("selectend",$),r.removeEventListener("squeeze",$),r.removeEventListener("squeezestart",$),r.removeEventListener("squeezeend",$),r.removeEventListener("end",q),r.removeEventListener("inputsourceschange",Y);for(let it=0;it<A.length;it++){let ot=C[it];ot!==null&&(C[it]=null,A[it].disconnect(ot))}G=null,W=null,y.reset();for(let it in _)delete _[it];t.setRenderTarget(E),g=null,p=null,f=null,r=null,S=null,Ot.stop(),n.isPresenting=!1,t.setPixelRatio(I),t.setSize(L.width,L.height,!1),n.dispatchEvent({type:"sessionend"})}this.setFramebufferScaleFactor=function(it){s=it,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change framebuffer scale while presenting.")},this.setReferenceSpaceType=function(it){l=it,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change reference space type while presenting.")},this.getReferenceSpace=function(){return h||a},this.setReferenceSpace=function(it){h=it},this.getBaseLayer=function(){return p!==null?p:g},this.getBinding=function(){return f===null&&b&&(f=new XRWebGLBinding(r,e)),f},this.getFrame=function(){return x},this.getSession=function(){return r},this.setSession=async function(it){if(r=it,r!==null){if(E=t.getRenderTarget(),r.addEventListener("select",$),r.addEventListener("selectstart",$),r.addEventListener("selectend",$),r.addEventListener("squeeze",$),r.addEventListener("squeezestart",$),r.addEventListener("squeezeend",$),r.addEventListener("end",q),r.addEventListener("inputsourceschange",Y),w.xrCompatible!==!0&&await e.makeXRCompatible(),I=t.getPixelRatio(),t.getSize(L),b&&"createProjectionLayer"in XRWebGLBinding.prototype){let ft=null,kt=null,Mt=null;w.depth&&(Mt=w.stencil?e.DEPTH24_STENCIL8:e.DEPTH_COMPONENT24,ft=w.stencil?oo:Zs,kt=w.stencil?so:Ir);let dt={colorFormat:e.RGBA8,depthFormat:Mt,scaleFactor:s};f=this.getBinding(),p=f.createProjectionLayer(dt),r.updateRenderState({layers:[p]}),t.setPixelRatio(1),t.setSize(p.textureWidth,p.textureHeight,!1),S=new Wi(p.textureWidth,p.textureHeight,{format:xn,type:Ci,depthTexture:new ha(p.textureWidth,p.textureHeight,kt,void 0,void 0,void 0,void 0,void 0,void 0,ft),stencilBuffer:w.stencil,colorSpace:t.outputColorSpace,samples:w.antialias?4:0,resolveDepthBuffer:p.ignoreDepthValues===!1,resolveStencilBuffer:p.ignoreDepthValues===!1})}else{let ft={antialias:w.antialias,alpha:!0,depth:w.depth,stencil:w.stencil,framebufferScaleFactor:s};g=new XRWebGLLayer(r,e,ft),r.updateRenderState({baseLayer:g}),t.setPixelRatio(1),t.setSize(g.framebufferWidth,g.framebufferHeight,!1),S=new Wi(g.framebufferWidth,g.framebufferHeight,{format:xn,type:Ci,colorSpace:t.outputColorSpace,stencilBuffer:w.stencil,resolveDepthBuffer:g.ignoreDepthValues===!1,resolveStencilBuffer:g.ignoreDepthValues===!1})}S.isXRRenderTarget=!0,this.setFoveation(u),h=null,a=await r.requestReferenceSpace(l),Ot.setContext(r),Ot.start(),n.isPresenting=!0,n.dispatchEvent({type:"sessionstart"})}},this.getEnvironmentBlendMode=function(){if(r!==null)return r.environmentBlendMode},this.getDepthTexture=function(){return y.getDepthTexture()};function Y(it){for(let ot=0;ot<it.removed.length;ot++){let ft=it.removed[ot],kt=C.indexOf(ft);kt>=0&&(C[kt]=null,A[kt].disconnect(ft))}for(let ot=0;ot<it.added.length;ot++){let ft=it.added[ot],kt=C.indexOf(ft);if(kt===-1){for(let dt=0;dt<A.length;dt++)if(dt>=C.length){C.push(ft),kt=dt;break}else if(C[dt]===null){C[dt]=ft,kt=dt;break}if(kt===-1)break}let Mt=A[kt];Mt&&Mt.connect(ft)}}let X=new K,j=new K;function et(it,ot,ft){X.setFromMatrixPosition(ot.matrixWorld),j.setFromMatrixPosition(ft.matrixWorld);let kt=X.distanceTo(j),Mt=ot.projectionMatrix.elements,dt=ft.projectionMatrix.elements,Dt=Mt[14]/(Mt[10]-1),H=Mt[14]/(Mt[10]+1),ae=(Mt[9]+1)/Mt[5],Xt=(Mt[9]-1)/Mt[5],Zt=(Mt[8]-1)/Mt[0],Ht=(dt[8]+1)/dt[0],fe=Dt*Zt,ht=Dt*Ht,Ft=kt/(-Zt+Ht),de=Ft*-Zt;if(ot.matrixWorld.decompose(it.position,it.quaternion,it.scale),it.translateX(de),it.translateZ(Ft),it.matrixWorld.compose(it.position,it.quaternion,it.scale),it.matrixWorldInverse.copy(it.matrixWorld).invert(),Mt[10]===-1)it.projectionMatrix.copy(ot.projectionMatrix),it.projectionMatrixInverse.copy(ot.projectionMatrixInverse);else{let ne=Dt+Ft,z=H+Ft,N=fe-de,Q=ht+(kt-de),mt=ae*H/z*ne,bt=Xt*H/z*ne;it.projectionMatrix.makePerspective(N,Q,mt,bt,ne,z),it.projectionMatrixInverse.copy(it.projectionMatrix).invert()}}function yt(it,ot){ot===null?it.matrixWorld.copy(it.matrix):it.matrixWorld.multiplyMatrices(ot.matrixWorld,it.matrix),it.matrixWorldInverse.copy(it.matrixWorld).invert()}this.updateCamera=function(it){if(r===null)return;let ot=it.near,ft=it.far;y.texture!==null&&(y.depthNear>0&&(ot=y.depthNear),y.depthFar>0&&(ft=y.depthFar)),U.near=P.near=R.near=ot,U.far=P.far=R.far=ft,(G!==U.near||W!==U.far)&&(r.updateRenderState({depthNear:U.near,depthFar:U.far}),G=U.near,W=U.far),U.layers.mask=it.layers.mask|6,R.layers.mask=U.layers.mask&3,P.layers.mask=U.layers.mask&5;let kt=it.parent,Mt=U.cameras;yt(U,kt);for(let dt=0;dt<Mt.length;dt++)yt(Mt[dt],kt);Mt.length===2?et(U,R,P):U.projectionMatrix.copy(R.projectionMatrix),Ut(it,U,kt)};function Ut(it,ot,ft){ft===null?it.matrix.copy(ot.matrixWorld):(it.matrix.copy(ft.matrixWorld),it.matrix.invert(),it.matrix.multiply(ot.matrixWorld)),it.matrix.decompose(it.position,it.quaternion,it.scale),it.updateMatrixWorld(!0),it.projectionMatrix.copy(ot.projectionMatrix),it.projectionMatrixInverse.copy(ot.projectionMatrixInverse),it.isPerspectiveCamera&&(it.fov=Kc*2*Math.atan(1/it.projectionMatrix.elements[5]),it.zoom=1)}this.getCamera=function(){return U},this.getFoveation=function(){if(!(p===null&&g===null))return u},this.setFoveation=function(it){u=it,p!==null&&(p.fixedFoveation=it),g!==null&&g.fixedFoveation!==void 0&&(g.fixedFoveation=it)},this.hasDepthSensing=function(){return y.texture!==null},this.getDepthSensingMesh=function(){return y.getMesh(U)},this.getCameraTexture=function(it){return _[it]};let pt=null;function It(it,ot){if(d=ot.getViewerPose(h||a),x=ot,d!==null){let ft=d.views;g!==null&&(t.setRenderTargetFramebuffer(S,g.framebuffer),t.setRenderTarget(S));let kt=!1;ft.length!==U.cameras.length&&(U.cameras.length=0,kt=!0);for(let H=0;H<ft.length;H++){let ae=ft[H],Xt=null;if(g!==null)Xt=g.getViewport(ae);else{let Ht=f.getViewSubImage(p,ae);Xt=Ht.viewport,H===0&&(t.setRenderTargetTextures(S,Ht.colorTexture,Ht.depthStencilTexture),t.setRenderTarget(S))}let Zt=B[H];Zt===void 0&&(Zt=new En,Zt.layers.enable(H),Zt.viewport=new De,B[H]=Zt),Zt.matrix.fromArray(ae.transform.matrix),Zt.matrix.decompose(Zt.position,Zt.quaternion,Zt.scale),Zt.projectionMatrix.fromArray(ae.projectionMatrix),Zt.projectionMatrixInverse.copy(Zt.projectionMatrix).invert(),Zt.viewport.set(Xt.x,Xt.y,Xt.width,Xt.height),H===0&&(U.matrix.copy(Zt.matrix),U.matrix.decompose(U.position,U.quaternion,U.scale)),kt===!0&&U.cameras.push(Zt)}let Mt=r.enabledFeatures;if(Mt&&Mt.includes("depth-sensing")&&r.depthUsage=="gpu-optimized"&&b){f=n.getBinding();let H=f.getDepthInformation(ft[0]);H&&H.isValid&&H.texture&&y.init(H,r.renderState)}if(Mt&&Mt.includes("camera-access")&&b){t.state.unbindTexture(),f=n.getBinding();for(let H=0;H<ft.length;H++){let ae=ft[H].camera;if(ae){let Xt=_[ae];Xt||(Xt=new ua,_[ae]=Xt);let Zt=f.getCameraImage(ae);Xt.sourceTexture=Zt}}}}for(let ft=0;ft<A.length;ft++){let kt=C[ft],Mt=A[ft];kt!==null&&Mt!==void 0&&Mt.update(kt,ot,h||a)}pt&&pt(it,ot),ot.detectedPlanes&&n.dispatchEvent({type:"planesdetected",data:ot}),x=null}let Ot=new Fg;Ot.setAnimationLoop(It),this.setAnimationLoop=function(it){pt=it},this.dispose=function(){}}},ms=new Cn,TE=new Le;function AE(i,t){function e(y,_){y.matrixAutoUpdate===!0&&y.updateMatrix(),_.value.copy(y.matrix)}function n(y,_){_.color.getRGB(y.fogColor.value,Cf(i)),_.isFog?(y.fogNear.value=_.near,y.fogFar.value=_.far):_.isFogExp2&&(y.fogDensity.value=_.density)}function r(y,_,w,E,S){_.isMeshBasicMaterial||_.isMeshLambertMaterial?s(y,_):_.isMeshToonMaterial?(s(y,_),f(y,_)):_.isMeshPhongMaterial?(s(y,_),d(y,_)):_.isMeshStandardMaterial?(s(y,_),p(y,_),_.isMeshPhysicalMaterial&&g(y,_,S)):_.isMeshMatcapMaterial?(s(y,_),x(y,_)):_.isMeshDepthMaterial?s(y,_):_.isMeshDistanceMaterial?(s(y,_),b(y,_)):_.isMeshNormalMaterial?s(y,_):_.isLineBasicMaterial?(a(y,_),_.isLineDashedMaterial&&l(y,_)):_.isPointsMaterial?u(y,_,w,E):_.isSpriteMaterial?h(y,_):_.isShadowMaterial?(y.color.value.copy(_.color),y.opacity.value=_.opacity):_.isShaderMaterial&&(_.uniformsNeedUpdate=!1)}function s(y,_){y.opacity.value=_.opacity,_.color&&y.diffuse.value.copy(_.color),_.emissive&&y.emissive.value.copy(_.emissive).multiplyScalar(_.emissiveIntensity),_.map&&(y.map.value=_.map,e(_.map,y.mapTransform)),_.alphaMap&&(y.alphaMap.value=_.alphaMap,e(_.alphaMap,y.alphaMapTransform)),_.bumpMap&&(y.bumpMap.value=_.bumpMap,e(_.bumpMap,y.bumpMapTransform),y.bumpScale.value=_.bumpScale,_.side===fn&&(y.bumpScale.value*=-1)),_.normalMap&&(y.normalMap.value=_.normalMap,e(_.normalMap,y.normalMapTransform),y.normalScale.value.copy(_.normalScale),_.side===fn&&y.normalScale.value.negate()),_.displacementMap&&(y.displacementMap.value=_.displacementMap,e(_.displacementMap,y.displacementMapTransform),y.displacementScale.value=_.displacementScale,y.displacementBias.value=_.displacementBias),_.emissiveMap&&(y.emissiveMap.value=_.emissiveMap,e(_.emissiveMap,y.emissiveMapTransform)),_.specularMap&&(y.specularMap.value=_.specularMap,e(_.specularMap,y.specularMapTransform)),_.alphaTest>0&&(y.alphaTest.value=_.alphaTest);let w=t.get(_),E=w.envMap,S=w.envMapRotation;E&&(y.envMap.value=E,ms.copy(S),ms.x*=-1,ms.y*=-1,ms.z*=-1,E.isCubeTexture&&E.isRenderTargetTexture===!1&&(ms.y*=-1,ms.z*=-1),y.envMapRotation.value.setFromMatrix4(TE.makeRotationFromEuler(ms)),y.flipEnvMap.value=E.isCubeTexture&&E.isRenderTargetTexture===!1?-1:1,y.reflectivity.value=_.reflectivity,y.ior.value=_.ior,y.refractionRatio.value=_.refractionRatio),_.lightMap&&(y.lightMap.value=_.lightMap,y.lightMapIntensity.value=_.lightMapIntensity,e(_.lightMap,y.lightMapTransform)),_.aoMap&&(y.aoMap.value=_.aoMap,y.aoMapIntensity.value=_.aoMapIntensity,e(_.aoMap,y.aoMapTransform))}function a(y,_){y.diffuse.value.copy(_.color),y.opacity.value=_.opacity,_.map&&(y.map.value=_.map,e(_.map,y.mapTransform))}function l(y,_){y.dashSize.value=_.dashSize,y.totalSize.value=_.dashSize+_.gapSize,y.scale.value=_.scale}function u(y,_,w,E){y.diffuse.value.copy(_.color),y.opacity.value=_.opacity,y.size.value=_.size*w,y.scale.value=E*.5,_.map&&(y.map.value=_.map,e(_.map,y.uvTransform)),_.alphaMap&&(y.alphaMap.value=_.alphaMap,e(_.alphaMap,y.alphaMapTransform)),_.alphaTest>0&&(y.alphaTest.value=_.alphaTest)}function h(y,_){y.diffuse.value.copy(_.color),y.opacity.value=_.opacity,y.rotation.value=_.rotation,_.map&&(y.map.value=_.map,e(_.map,y.mapTransform)),_.alphaMap&&(y.alphaMap.value=_.alphaMap,e(_.alphaMap,y.alphaMapTransform)),_.alphaTest>0&&(y.alphaTest.value=_.alphaTest)}function d(y,_){y.specular.value.copy(_.specular),y.shininess.value=Math.max(_.shininess,1e-4)}function f(y,_){_.gradientMap&&(y.gradientMap.value=_.gradientMap)}function p(y,_){y.metalness.value=_.metalness,_.metalnessMap&&(y.metalnessMap.value=_.metalnessMap,e(_.metalnessMap,y.metalnessMapTransform)),y.roughness.value=_.roughness,_.roughnessMap&&(y.roughnessMap.value=_.roughnessMap,e(_.roughnessMap,y.roughnessMapTransform)),_.envMap&&(y.envMapIntensity.value=_.envMapIntensity)}function g(y,_,w){y.ior.value=_.ior,_.sheen>0&&(y.sheenColor.value.copy(_.sheenColor).multiplyScalar(_.sheen),y.sheenRoughness.value=_.sheenRoughness,_.sheenColorMap&&(y.sheenColorMap.value=_.sheenColorMap,e(_.sheenColorMap,y.sheenColorMapTransform)),_.sheenRoughnessMap&&(y.sheenRoughnessMap.value=_.sheenRoughnessMap,e(_.sheenRoughnessMap,y.sheenRoughnessMapTransform))),_.clearcoat>0&&(y.clearcoat.value=_.clearcoat,y.clearcoatRoughness.value=_.clearcoatRoughness,_.clearcoatMap&&(y.clearcoatMap.value=_.clearcoatMap,e(_.clearcoatMap,y.clearcoatMapTransform)),_.clearcoatRoughnessMap&&(y.clearcoatRoughnessMap.value=_.clearcoatRoughnessMap,e(_.clearcoatRoughnessMap,y.clearcoatRoughnessMapTransform)),_.clearcoatNormalMap&&(y.clearcoatNormalMap.value=_.clearcoatNormalMap,e(_.clearcoatNormalMap,y.clearcoatNormalMapTransform),y.clearcoatNormalScale.value.copy(_.clearcoatNormalScale),_.side===fn&&y.clearcoatNormalScale.value.negate())),_.dispersion>0&&(y.dispersion.value=_.dispersion),_.iridescence>0&&(y.iridescence.value=_.iridescence,y.iridescenceIOR.value=_.iridescenceIOR,y.iridescenceThicknessMinimum.value=_.iridescenceThicknessRange[0],y.iridescenceThicknessMaximum.value=_.iridescenceThicknessRange[1],_.iridescenceMap&&(y.iridescenceMap.value=_.iridescenceMap,e(_.iridescenceMap,y.iridescenceMapTransform)),_.iridescenceThicknessMap&&(y.iridescenceThicknessMap.value=_.iridescenceThicknessMap,e(_.iridescenceThicknessMap,y.iridescenceThicknessMapTransform))),_.transmission>0&&(y.transmission.value=_.transmission,y.transmissionSamplerMap.value=w.texture,y.transmissionSamplerSize.value.set(w.width,w.height),_.transmissionMap&&(y.transmissionMap.value=_.transmissionMap,e(_.transmissionMap,y.transmissionMapTransform)),y.thickness.value=_.thickness,_.thicknessMap&&(y.thicknessMap.value=_.thicknessMap,e(_.thicknessMap,y.thicknessMapTransform)),y.attenuationDistance.value=_.attenuationDistance,y.attenuationColor.value.copy(_.attenuationColor)),_.anisotropy>0&&(y.anisotropyVector.value.set(_.anisotropy*Math.cos(_.anisotropyRotation),_.anisotropy*Math.sin(_.anisotropyRotation)),_.anisotropyMap&&(y.anisotropyMap.value=_.anisotropyMap,e(_.anisotropyMap,y.anisotropyMapTransform))),y.specularIntensity.value=_.specularIntensity,y.specularColor.value.copy(_.specularColor),_.specularColorMap&&(y.specularColorMap.value=_.specularColorMap,e(_.specularColorMap,y.specularColorMapTransform)),_.specularIntensityMap&&(y.specularIntensityMap.value=_.specularIntensityMap,e(_.specularIntensityMap,y.specularIntensityMapTransform))}function x(y,_){_.matcap&&(y.matcap.value=_.matcap)}function b(y,_){let w=t.get(_).light;y.referencePosition.value.setFromMatrixPosition(w.matrixWorld),y.nearDistance.value=w.shadow.camera.near,y.farDistance.value=w.shadow.camera.far}return{refreshFogUniforms:n,refreshMaterialUniforms:r}}function CE(i,t,e,n){let r={},s={},a=[],l=i.getParameter(i.MAX_UNIFORM_BUFFER_BINDINGS);function u(w,E){let S=E.program;n.uniformBlockBinding(w,S)}function h(w,E){let S=r[w.id];S===void 0&&(x(w),S=d(w),r[w.id]=S,w.addEventListener("dispose",y));let A=E.program;n.updateUBOMapping(w,A);let C=t.render.frame;s[w.id]!==C&&(p(w),s[w.id]=C)}function d(w){let E=f();w.__bindingPointIndex=E;let S=i.createBuffer(),A=w.__size,C=w.usage;return i.bindBuffer(i.UNIFORM_BUFFER,S),i.bufferData(i.UNIFORM_BUFFER,A,C),i.bindBuffer(i.UNIFORM_BUFFER,null),i.bindBufferBase(i.UNIFORM_BUFFER,E,S),S}function f(){for(let w=0;w<l;w++)if(a.indexOf(w)===-1)return a.push(w),w;return console.error("THREE.WebGLRenderer: Maximum number of simultaneously usable uniforms groups reached."),0}function p(w){let E=r[w.id],S=w.uniforms,A=w.__cache;i.bindBuffer(i.UNIFORM_BUFFER,E);for(let C=0,L=S.length;C<L;C++){let I=Array.isArray(S[C])?S[C]:[S[C]];for(let R=0,P=I.length;R<P;R++){let B=I[R];if(g(B,C,R,A)===!0){let U=B.__offset,G=Array.isArray(B.value)?B.value:[B.value],W=0;for(let $=0;$<G.length;$++){let q=G[$],Y=b(q);typeof q=="number"||typeof q=="boolean"?(B.__data[0]=q,i.bufferSubData(i.UNIFORM_BUFFER,U+W,B.__data)):q.isMatrix3?(B.__data[0]=q.elements[0],B.__data[1]=q.elements[1],B.__data[2]=q.elements[2],B.__data[3]=0,B.__data[4]=q.elements[3],B.__data[5]=q.elements[4],B.__data[6]=q.elements[5],B.__data[7]=0,B.__data[8]=q.elements[6],B.__data[9]=q.elements[7],B.__data[10]=q.elements[8],B.__data[11]=0):(q.toArray(B.__data,W),W+=Y.storage/Float32Array.BYTES_PER_ELEMENT)}i.bufferSubData(i.UNIFORM_BUFFER,U,B.__data)}}}i.bindBuffer(i.UNIFORM_BUFFER,null)}function g(w,E,S,A){let C=w.value,L=E+"_"+S;if(A[L]===void 0)return typeof C=="number"||typeof C=="boolean"?A[L]=C:A[L]=C.clone(),!0;{let I=A[L];if(typeof C=="number"||typeof C=="boolean"){if(I!==C)return A[L]=C,!0}else if(I.equals(C)===!1)return I.copy(C),!0}return!1}function x(w){let E=w.uniforms,S=0,A=16;for(let L=0,I=E.length;L<I;L++){let R=Array.isArray(E[L])?E[L]:[E[L]];for(let P=0,B=R.length;P<B;P++){let U=R[P],G=Array.isArray(U.value)?U.value:[U.value];for(let W=0,$=G.length;W<$;W++){let q=G[W],Y=b(q),X=S%A,j=X%Y.boundary,et=X+j;S+=j,et!==0&&A-et<Y.storage&&(S+=A-et),U.__data=new Float32Array(Y.storage/Float32Array.BYTES_PER_ELEMENT),U.__offset=S,S+=Y.storage}}}let C=S%A;return C>0&&(S+=A-C),w.__size=S,w.__cache={},this}function b(w){let E={boundary:0,storage:0};return typeof w=="number"||typeof w=="boolean"?(E.boundary=4,E.storage=4):w.isVector2?(E.boundary=8,E.storage=8):w.isVector3||w.isColor?(E.boundary=16,E.storage=12):w.isVector4?(E.boundary=16,E.storage=16):w.isMatrix3?(E.boundary=48,E.storage=48):w.isMatrix4?(E.boundary=64,E.storage=64):w.isTexture?console.warn("THREE.WebGLRenderer: Texture samplers can not be part of an uniforms group."):console.warn("THREE.WebGLRenderer: Unsupported uniform value type.",w),E}function y(w){let E=w.target;E.removeEventListener("dispose",y);let S=a.indexOf(E.__bindingPointIndex);a.splice(S,1),i.deleteBuffer(r[E.id]),delete r[E.id],delete s[E.id]}function _(){for(let w in r)i.deleteBuffer(r[w]);a=[],r={},s={}}return{bind:u,update:h,dispose:_}}var Dg=class{constructor(t={}){let{canvas:e=rg(),context:n=null,depth:r=!0,stencil:s=!1,alpha:a=!1,antialias:l=!1,premultipliedAlpha:u=!0,preserveDrawingBuffer:h=!1,powerPreference:d="default",failIfMajorPerformanceCaveat:f=!1,reversedDepthBuffer:p=!1}=t;this.isWebGLRenderer=!0;let g;if(n!==null){if(typeof WebGLRenderingContext<"u"&&n instanceof WebGLRenderingContext)throw new Error("THREE.WebGLRenderer: WebGL 1 is not supported since r163.");g=n.getContextAttributes().alpha}else g=a;let x=new Uint32Array(4),b=new Int32Array(4),y=null,_=null,w=[],E=[];this.domElement=e,this.debug={checkShaderErrors:!0,onShaderError:null},this.autoClear=!0,this.autoClearColor=!0,this.autoClearDepth=!0,this.autoClearStencil=!0,this.sortObjects=!0,this.clippingPlanes=[],this.localClippingEnabled=!1,this.toneMapping=hr,this.toneMappingExposure=1,this.transmissionResolutionScale=1;let S=this,A=!1;this._outputColorSpace=wn;let C=0,L=0,I=null,R=-1,P=null,B=new De,U=new De,G=null,W=new qt(0),$=0,q=e.width,Y=e.height,X=1,j=null,et=null,yt=new De(0,0,q,Y),Ut=new De(0,0,q,Y),pt=!1,It=new eo,Ot=!1,it=!1,ot=new Le,ft=new K,kt=new De,Mt={background:null,fog:null,environment:null,overrideMaterial:null,isScene:!0},dt=!1;function Dt(){return I===null?X:1}let H=n;function ae(k,tt){return e.getContext(k,tt)}try{let k={alpha:!0,depth:r,stencil:s,antialias:l,premultipliedAlpha:u,preserveDrawingBuffer:h,powerPreference:d,failIfMajorPerformanceCaveat:f};if("setAttribute"in e&&e.setAttribute("data-engine",`three.js r${"180"}`),e.addEventListener("webglcontextlost",Lt,!1),e.addEventListener("webglcontextrestored",Yt,!1),e.addEventListener("webglcontextcreationerror",At,!1),H===null){let tt="webgl2";if(H=ae(tt,k),H===null)throw ae(tt)?new Error("Error creating WebGL context with your selected attributes."):new Error("Error creating WebGL context.")}}catch(k){throw console.error("THREE.WebGLRenderer: "+k.message),k}let Xt,Zt,Ht,fe,ht,Ft,de,ne,z,N,Q,mt,bt,at,Gt,Rt,Kt,Qt,Et,Bt,ue,te,zt,ge;function Z(){Xt=new qM(H),Xt.init(),te=new ME(H,Xt),Zt=new BM(H,Xt,t,te),Ht=new bE(H,Xt),Zt.reversedDepthBuffer&&p&&Ht.buffers.depth.setReversed(!0),fe=new jM(H),ht=new cE,Ft=new SE(H,Xt,Ht,ht,Zt,te,fe),de=new VM(S),ne=new XM(S),z=new eb(H),zt=new OM(H,z),N=new $M(H,z,fe,zt),Q=new JM(H,N,z,fe),Et=new ZM(H,Zt,Ft),Rt=new zM(ht),mt=new aE(S,de,ne,Xt,Zt,zt,Rt),bt=new AE(S,ht),at=new hE,Gt=new gE(Xt),Qt=new NM(S,de,ne,Ht,Q,g,u),Kt=new yE(S,Q,Zt),ge=new CE(H,fe,Zt,Ht),Bt=new kM(H,Xt,fe),ue=new YM(H,Xt,fe),fe.programs=mt.programs,S.capabilities=Zt,S.extensions=Xt,S.properties=ht,S.renderLists=at,S.shadowMap=Kt,S.state=Ht,S.info=fe}Z();let Pt=new Xf(S,H);this.xr=Pt,this.getContext=function(){return H},this.getContextAttributes=function(){return H.getContextAttributes()},this.forceContextLoss=function(){let k=Xt.get("WEBGL_lose_context");k&&k.loseContext()},this.forceContextRestore=function(){let k=Xt.get("WEBGL_lose_context");k&&k.restoreContext()},this.getPixelRatio=function(){return X},this.setPixelRatio=function(k){k!==void 0&&(X=k,this.setSize(q,Y,!1))},this.getSize=function(k){return k.set(q,Y)},this.setSize=function(k,tt,lt=!0){if(Pt.isPresenting){console.warn("THREE.WebGLRenderer: Can't change size while VR device is presenting.");return}q=k,Y=tt,e.width=Math.floor(k*X),e.height=Math.floor(tt*X),lt===!0&&(e.style.width=k+"px",e.style.height=tt+"px"),this.setViewport(0,0,k,tt)},this.getDrawingBufferSize=function(k){return k.set(q*X,Y*X).floor()},this.setDrawingBufferSize=function(k,tt,lt){q=k,Y=tt,X=lt,e.width=Math.floor(k*lt),e.height=Math.floor(tt*lt),this.setViewport(0,0,k,tt)},this.getCurrentViewport=function(k){return k.copy(B)},this.getViewport=function(k){return k.copy(yt)},this.setViewport=function(k,tt,lt,rt){k.isVector4?yt.set(k.x,k.y,k.z,k.w):yt.set(k,tt,lt,rt),Ht.viewport(B.copy(yt).multiplyScalar(X).round())},this.getScissor=function(k){return k.copy(Ut)},this.setScissor=function(k,tt,lt,rt){k.isVector4?Ut.set(k.x,k.y,k.z,k.w):Ut.set(k,tt,lt,rt),Ht.scissor(U.copy(Ut).multiplyScalar(X).round())},this.getScissorTest=function(){return pt},this.setScissorTest=function(k){Ht.setScissorTest(pt=k)},this.setOpaqueSort=function(k){j=k},this.setTransparentSort=function(k){et=k},this.getClearColor=function(k){return k.copy(Qt.getClearColor())},this.setClearColor=function(){Qt.setClearColor(...arguments)},this.getClearAlpha=function(){return Qt.getClearAlpha()},this.setClearAlpha=function(){Qt.setClearAlpha(...arguments)},this.clear=function(k=!0,tt=!0,lt=!0){let rt=0;if(k){let nt=!1;if(I!==null){let Ct=I.texture.format;nt=Ct===Bl||Ct===kl||Ct===Ol}if(nt){let Ct=I.texture.type,Nt=Ct===Ci||Ct===Ir||Ct===io||Ct===so||Ct===Ll||Ct===Ul,jt=Qt.getClearColor(),Wt=Qt.getClearAlpha(),le=jt.r,he=jt.g,re=jt.b;Nt?(x[0]=le,x[1]=he,x[2]=re,x[3]=Wt,H.clearBufferuiv(H.COLOR,0,x)):(b[0]=le,b[1]=he,b[2]=re,b[3]=Wt,H.clearBufferiv(H.COLOR,0,b))}else rt|=H.COLOR_BUFFER_BIT}tt&&(rt|=H.DEPTH_BUFFER_BIT),lt&&(rt|=H.STENCIL_BUFFER_BIT,this.state.buffers.stencil.setMask(4294967295)),H.clear(rt)},this.clearColor=function(){this.clear(!0,!1,!1)},this.clearDepth=function(){this.clear(!1,!0,!1)},this.clearStencil=function(){this.clear(!1,!1,!0)},this.dispose=function(){e.removeEventListener("webglcontextlost",Lt,!1),e.removeEventListener("webglcontextrestored",Yt,!1),e.removeEventListener("webglcontextcreationerror",At,!1),Qt.dispose(),at.dispose(),Gt.dispose(),ht.dispose(),de.dispose(),ne.dispose(),Q.dispose(),zt.dispose(),ge.dispose(),mt.dispose(),Pt.dispose(),Pt.removeEventListener("sessionstart",rn),Pt.removeEventListener("sessionend",Jn),Zi.stop()};function Lt(k){k.preventDefault(),console.log("THREE.WebGLRenderer: Context Lost."),A=!0}function Yt(){console.log("THREE.WebGLRenderer: Context Restored."),A=!1;let k=fe.autoReset,tt=Kt.enabled,lt=Kt.autoUpdate,rt=Kt.needsUpdate,nt=Kt.type;Z(),fe.autoReset=k,Kt.enabled=tt,Kt.autoUpdate=lt,Kt.needsUpdate=rt,Kt.type=nt}function At(k){console.error("THREE.WebGLRenderer: A WebGL context could not be created. Reason: ",k.statusMessage)}function xt(k){let tt=k.target;tt.removeEventListener("dispose",xt),$t(tt)}function $t(k){ct(k),ht.remove(k)}function ct(k){let tt=ht.get(k).programs;tt!==void 0&&(tt.forEach(function(lt){mt.releaseProgram(lt)}),k.isShaderMaterial&&mt.releaseShaderCache(k))}this.renderBufferDirect=function(k,tt,lt,rt,nt,Ct){tt===null&&(tt=Mt);let Nt=nt.isMesh&&nt.matrixWorld.determinant()<0,jt=yo(k,tt,lt,rt,nt);Ht.setMaterial(rt,Nt);let Wt=lt.index,le=1;if(rt.wireframe===!0){if(Wt=N.getWireframeAttribute(lt),Wt===void 0)return;le=2}let he=lt.drawRange,re=lt.attributes.position,pe=he.start*le,Ce=(he.start+he.count)*le;Ct!==null&&(pe=Math.max(pe,Ct.start*le),Ce=Math.min(Ce,(Ct.start+Ct.count)*le)),Wt!==null?(pe=Math.max(pe,0),Ce=Math.min(Ce,Wt.count)):re!=null&&(pe=Math.max(pe,0),Ce=Math.min(Ce,re.count));let Jt=Ce-pe;if(Jt<0||Jt===1/0)return;zt.setup(nt,rt,jt,lt,Wt);let Ne,Pe=Bt;if(Wt!==null&&(Ne=z.get(Wt),Pe=ue,Pe.setIndex(Ne)),nt.isMesh)rt.wireframe===!0?(Ht.setLineWidth(rt.wireframeLinewidth*Dt()),Pe.setMode(H.LINES)):Pe.setMode(H.TRIANGLES);else if(nt.isLine){let ce=rt.linewidth;ce===void 0&&(ce=1),Ht.setLineWidth(ce*Dt()),nt.isLineSegments?Pe.setMode(H.LINES):nt.isLineLoop?Pe.setMode(H.LINE_LOOP):Pe.setMode(H.LINE_STRIP)}else nt.isPoints?Pe.setMode(H.POINTS):nt.isSprite&&Pe.setMode(H.TRIANGLES);if(nt.isBatchedMesh)if(nt._multiDrawInstances!==null)Js("THREE.WebGLRenderer: renderMultiDrawInstances has been deprecated and will be removed in r184. Append to renderMultiDraw arguments and use indirection."),Pe.renderMultiDrawInstances(nt._multiDrawStarts,nt._multiDrawCounts,nt._multiDrawCount,nt._multiDrawInstances);else if(Xt.get("WEBGL_multi_draw"))Pe.renderMultiDraw(nt._multiDrawStarts,nt._multiDrawCounts,nt._multiDrawCount);else{let ce=nt._multiDrawStarts,Oe=nt._multiDrawCounts,Te=nt._multiDrawCount,dn=Wt?z.get(Wt).bytesPerElement:1,dr=ht.get(rt).currentProgram.getUniforms();for(let sn=0;sn<Te;sn++)dr.setValue(H,"_gl_DrawID",sn),Pe.render(ce[sn]/dn,Oe[sn])}else if(nt.isInstancedMesh)Pe.renderInstances(pe,Jt,nt.count);else if(lt.isInstancedBufferGeometry){let ce=lt._maxInstanceCount!==void 0?lt._maxInstanceCount:1/0,Oe=Math.min(lt.instanceCount,ce);Pe.renderInstances(pe,Jt,Oe)}else Pe.render(pe,Jt)};function gt(k,tt,lt){k.transparent===!0&&k.side===Rn&&k.forceSinglePass===!1?(k.side=fn,k.needsUpdate=!0,xs(k,tt,lt),k.side=Mi,k.needsUpdate=!0,xs(k,tt,lt),k.side=Rn):xs(k,tt,lt)}this.compile=function(k,tt,lt=null){lt===null&&(lt=k),_=Gt.get(lt),_.init(tt),E.push(_),lt.traverseVisible(function(nt){nt.isLight&&nt.layers.test(tt.layers)&&(_.pushLight(nt),nt.castShadow&&_.pushShadow(nt))}),k!==lt&&k.traverseVisible(function(nt){nt.isLight&&nt.layers.test(tt.layers)&&(_.pushLight(nt),nt.castShadow&&_.pushShadow(nt))}),_.setupLights();let rt=new Set;return k.traverse(function(nt){if(!(nt.isMesh||nt.isPoints||nt.isLine||nt.isSprite))return;let Ct=nt.material;if(Ct)if(Array.isArray(Ct))for(let Nt=0;Nt<Ct.length;Nt++){let jt=Ct[Nt];gt(jt,lt,nt),rt.add(jt)}else gt(Ct,lt,nt),rt.add(Ct)}),_=E.pop(),rt},this.compileAsync=function(k,tt,lt=null){let rt=this.compile(k,tt,lt);return new Promise(nt=>{function Ct(){if(rt.forEach(function(Nt){ht.get(Nt).currentProgram.isReady()&&rt.delete(Nt)}),rt.size===0){nt(k);return}setTimeout(Ct,10)}Xt.get("KHR_parallel_shader_compile")!==null?Ct():setTimeout(Ct,10)})};let ye=null;function Zn(k){ye&&ye(k)}function rn(){Zi.stop()}function Jn(){Zi.start()}let Zi=new Fg;Zi.setAnimationLoop(Zn),typeof self<"u"&&Zi.setContext(self),this.setAnimationLoop=function(k){ye=k,Pt.setAnimationLoop(k),k===null?Zi.stop():Zi.start()},Pt.addEventListener("sessionstart",rn),Pt.addEventListener("sessionend",Jn),this.render=function(k,tt){if(tt!==void 0&&tt.isCamera!==!0){console.error("THREE.WebGLRenderer.render: camera is not an instance of THREE.Camera.");return}if(A===!0)return;if(k.matrixWorldAutoUpdate===!0&&k.updateMatrixWorld(),tt.parent===null&&tt.matrixWorldAutoUpdate===!0&&tt.updateMatrixWorld(),Pt.enabled===!0&&Pt.isPresenting===!0&&(Pt.cameraAutoUpdate===!0&&Pt.updateCamera(tt),tt=Pt.getCamera()),k.isScene===!0&&k.onBeforeRender(S,k,tt,I),_=Gt.get(k,E.length),_.init(tt),E.push(_),ot.multiplyMatrices(tt.projectionMatrix,tt.matrixWorldInverse),It.setFromProjectionMatrix(ot,bi,tt.reversedDepth),it=this.localClippingEnabled,Ot=Rt.init(this.clippingPlanes,it),y=at.get(k,w.length),y.init(),w.push(y),Pt.enabled===!0&&Pt.isPresenting===!0){let Ct=S.xr.getDepthSensingMesh();Ct!==null&&On(Ct,tt,-1/0,S.sortObjects)}On(k,tt,0,S.sortObjects),y.finish(),S.sortObjects===!0&&y.sort(j,et),dt=Pt.enabled===!1||Pt.isPresenting===!1||Pt.hasDepthSensing()===!1,dt&&Qt.addToRenderList(y,k),this.info.render.frame++,Ot===!0&&Rt.beginShadows();let lt=_.state.shadowsArray;Kt.render(lt,k,tt),Ot===!0&&Rt.endShadows(),this.info.autoReset===!0&&this.info.reset();let rt=y.opaque,nt=y.transmissive;if(_.setupLights(),tt.isArrayCamera){let Ct=tt.cameras;if(nt.length>0)for(let Nt=0,jt=Ct.length;Nt<jt;Nt++){let Wt=Ct[Nt];ka(rt,nt,k,Wt)}dt&&Qt.render(k);for(let Nt=0,jt=Ct.length;Nt<jt;Nt++){let Wt=Ct[Nt];kr(y,k,Wt,Wt.viewport)}}else nt.length>0&&ka(rt,nt,k,tt),dt&&Qt.render(k),kr(y,k,tt);I!==null&&L===0&&(Ft.updateMultisampleRenderTarget(I),Ft.updateRenderTargetMipmap(I)),k.isScene===!0&&k.onAfterRender(S,k,tt),zt.resetDefaultState(),R=-1,P=null,E.pop(),E.length>0?(_=E[E.length-1],Ot===!0&&Rt.setGlobalState(S.clippingPlanes,_.state.camera)):_=null,w.pop(),w.length>0?y=w[w.length-1]:y=null};function On(k,tt,lt,rt){if(k.visible===!1)return;if(k.layers.test(tt.layers)){if(k.isGroup)lt=k.renderOrder;else if(k.isLOD)k.autoUpdate===!0&&k.update(tt);else if(k.isLight)_.pushLight(k),k.castShadow&&_.pushShadow(k);else if(k.isSprite){if(!k.frustumCulled||It.intersectsSprite(k)){rt&&kt.setFromMatrixPosition(k.matrixWorld).applyMatrix4(ot);let Nt=Q.update(k),jt=k.material;jt.visible&&y.push(k,Nt,jt,lt,kt.z,null)}}else if((k.isMesh||k.isLine||k.isPoints)&&(!k.frustumCulled||It.intersectsObject(k))){let Nt=Q.update(k),jt=k.material;if(rt&&(k.boundingSphere!==void 0?(k.boundingSphere===null&&k.computeBoundingSphere(),kt.copy(k.boundingSphere.center)):(Nt.boundingSphere===null&&Nt.computeBoundingSphere(),kt.copy(Nt.boundingSphere.center)),kt.applyMatrix4(k.matrixWorld).applyMatrix4(ot)),Array.isArray(jt)){let Wt=Nt.groups;for(let le=0,he=Wt.length;le<he;le++){let re=Wt[le],pe=jt[re.materialIndex];pe&&pe.visible&&y.push(k,Nt,pe,lt,kt.z,re)}}else jt.visible&&y.push(k,Nt,jt,lt,kt.z,null)}}let Ct=k.children;for(let Nt=0,jt=Ct.length;Nt<jt;Nt++)On(Ct[Nt],tt,lt,rt)}function kr(k,tt,lt,rt){let nt=k.opaque,Ct=k.transmissive,Nt=k.transparent;_.setupLightsView(lt),Ot===!0&&Rt.setGlobalState(S.clippingPlanes,lt),rt&&Ht.viewport(B.copy(rt)),nt.length>0&&ys(nt,tt,lt),Ct.length>0&&ys(Ct,tt,lt),Nt.length>0&&ys(Nt,tt,lt),Ht.buffers.depth.setTest(!0),Ht.buffers.depth.setMask(!0),Ht.buffers.color.setMask(!0),Ht.setPolygonOffset(!1)}function ka(k,tt,lt,rt){if((lt.isScene===!0?lt.overrideMaterial:null)!==null)return;_.state.transmissionRenderTarget[rt.id]===void 0&&(_.state.transmissionRenderTarget[rt.id]=new Wi(1,1,{generateMipmaps:!0,type:Xt.has("EXT_color_buffer_half_float")||Xt.has("EXT_color_buffer_float")?ro:Ci,minFilter:oi,samples:4,stencilBuffer:s,resolveDepthBuffer:!1,resolveStencilBuffer:!1,colorSpace:Ae.workingColorSpace}));let Ct=_.state.transmissionRenderTarget[rt.id],Nt=rt.viewport||B;Ct.setSize(Nt.z*S.transmissionResolutionScale,Nt.w*S.transmissionResolutionScale);let jt=S.getRenderTarget(),Wt=S.getActiveCubeFace(),le=S.getActiveMipmapLevel();S.setRenderTarget(Ct),S.getClearColor(W),$=S.getClearAlpha(),$<1&&S.setClearColor(16777215,.5),S.clear(),dt&&Qt.render(lt);let he=S.toneMapping;S.toneMapping=hr;let re=rt.viewport;if(rt.viewport!==void 0&&(rt.viewport=void 0),_.setupLightsView(rt),Ot===!0&&Rt.setGlobalState(S.clippingPlanes,rt),ys(k,lt,rt),Ft.updateMultisampleRenderTarget(Ct),Ft.updateRenderTargetMipmap(Ct),Xt.has("WEBGL_multisampled_render_to_texture")===!1){let pe=!1;for(let Ce=0,Jt=tt.length;Ce<Jt;Ce++){let Ne=tt[Ce],Pe=Ne.object,ce=Ne.geometry,Oe=Ne.material,Te=Ne.group;if(Oe.side===Rn&&Pe.layers.test(rt.layers)){let dn=Oe.side;Oe.side=fn,Oe.needsUpdate=!0,Kn(Pe,lt,rt,ce,Oe,Te),Oe.side=dn,Oe.needsUpdate=!0,pe=!0}}pe===!0&&(Ft.updateMultisampleRenderTarget(Ct),Ft.updateRenderTargetMipmap(Ct))}S.setRenderTarget(jt,Wt,le),S.setClearColor(W,$),re!==void 0&&(rt.viewport=re),S.toneMapping=he}function ys(k,tt,lt){let rt=tt.isScene===!0?tt.overrideMaterial:null;for(let nt=0,Ct=k.length;nt<Ct;nt++){let Nt=k[nt],jt=Nt.object,Wt=Nt.geometry,le=Nt.group,he=Nt.material;he.allowOverride===!0&&rt!==null&&(he=rt),jt.layers.test(lt.layers)&&Kn(jt,tt,lt,Wt,he,le)}}function Kn(k,tt,lt,rt,nt,Ct){k.onBeforeRender(S,tt,lt,rt,nt,Ct),k.modelViewMatrix.multiplyMatrices(lt.matrixWorldInverse,k.matrixWorld),k.normalMatrix.getNormalMatrix(k.modelViewMatrix),nt.onBeforeRender(S,tt,lt,rt,k,Ct),nt.transparent===!0&&nt.side===Rn&&nt.forceSinglePass===!1?(nt.side=fn,nt.needsUpdate=!0,S.renderBufferDirect(lt,tt,rt,nt,k,Ct),nt.side=Mi,nt.needsUpdate=!0,S.renderBufferDirect(lt,tt,rt,nt,k,Ct),nt.side=Rn):S.renderBufferDirect(lt,tt,rt,nt,k,Ct),k.onAfterRender(S,tt,lt,rt,nt,Ct)}function xs(k,tt,lt){tt.isScene!==!0&&(tt=Mt);let rt=ht.get(k),nt=_.state.lights,Ct=_.state.shadowsArray,Nt=nt.state.version,jt=mt.getParameters(k,nt.state,Ct,tt,lt),Wt=mt.getProgramCacheKey(jt),le=rt.programs;rt.environment=k.isMeshStandardMaterial?tt.environment:null,rt.fog=tt.fog,rt.envMap=(k.isMeshStandardMaterial?ne:de).get(k.envMap||rt.environment),rt.envMapRotation=rt.environment!==null&&k.envMap===null?tt.environmentRotation:k.envMapRotation,le===void 0&&(k.addEventListener("dispose",xt),le=new Map,rt.programs=le);let he=le.get(Wt);if(he!==void 0){if(rt.currentProgram===he&&rt.lightsStateVersion===Nt)return zr(k,jt),he}else jt.uniforms=mt.getUniforms(k),k.onBeforeCompile(jt,S),he=mt.acquireProgram(jt,Wt),le.set(Wt,he),rt.uniforms=jt.uniforms;let re=rt.uniforms;return(!k.isShaderMaterial&&!k.isRawShaderMaterial||k.clipping===!0)&&(re.clippingPlanes=Rt.uniform),zr(k,jt),rt.needsLights=Uh(k),rt.lightsStateVersion=Nt,rt.needsLights&&(re.ambientLightColor.value=nt.state.ambient,re.lightProbe.value=nt.state.probe,re.directionalLights.value=nt.state.directional,re.directionalLightShadows.value=nt.state.directionalShadow,re.spotLights.value=nt.state.spot,re.spotLightShadows.value=nt.state.spotShadow,re.rectAreaLights.value=nt.state.rectArea,re.ltc_1.value=nt.state.rectAreaLTC1,re.ltc_2.value=nt.state.rectAreaLTC2,re.pointLights.value=nt.state.point,re.pointLightShadows.value=nt.state.pointShadow,re.hemisphereLights.value=nt.state.hemi,re.directionalShadowMap.value=nt.state.directionalShadowMap,re.directionalShadowMatrix.value=nt.state.directionalShadowMatrix,re.spotShadowMap.value=nt.state.spotShadowMap,re.spotLightMatrix.value=nt.state.spotLightMatrix,re.spotLightMap.value=nt.state.spotLightMap,re.pointShadowMap.value=nt.state.pointShadowMap,re.pointShadowMatrix.value=nt.state.pointShadowMatrix),rt.currentProgram=he,rt.uniformsList=null,he}function Br(k){if(k.uniformsList===null){let tt=k.currentProgram.getUniforms();k.uniformsList=lo.seqWithValue(tt.seq,k.uniforms)}return k.uniformsList}function zr(k,tt){let lt=ht.get(k);lt.outputColorSpace=tt.outputColorSpace,lt.batching=tt.batching,lt.batchingColor=tt.batchingColor,lt.instancing=tt.instancing,lt.instancingColor=tt.instancingColor,lt.instancingMorph=tt.instancingMorph,lt.skinning=tt.skinning,lt.morphTargets=tt.morphTargets,lt.morphNormals=tt.morphNormals,lt.morphColors=tt.morphColors,lt.morphTargetsCount=tt.morphTargetsCount,lt.numClippingPlanes=tt.numClippingPlanes,lt.numIntersection=tt.numClipIntersection,lt.vertexAlphas=tt.vertexAlphas,lt.vertexTangents=tt.vertexTangents,lt.toneMapping=tt.toneMapping}function yo(k,tt,lt,rt,nt){tt.isScene!==!0&&(tt=Mt),Ft.resetTextureUnits();let Ct=tt.fog,Nt=rt.isMeshStandardMaterial?tt.environment:null,jt=I===null?S.outputColorSpace:I.isXRRenderTarget===!0?I.texture.colorSpace:cs,Wt=(rt.isMeshStandardMaterial?ne:de).get(rt.envMap||Nt),le=rt.vertexColors===!0&&!!lt.attributes.color&&lt.attributes.color.itemSize===4,he=!!lt.attributes.tangent&&(!!rt.normalMap||rt.anisotropy>0),re=!!lt.morphAttributes.position,pe=!!lt.morphAttributes.normal,Ce=!!lt.morphAttributes.color,Jt=hr;rt.toneMapped&&(I===null||I.isXRRenderTarget===!0)&&(Jt=S.toneMapping);let Ne=lt.morphAttributes.position||lt.morphAttributes.normal||lt.morphAttributes.color,Pe=Ne!==void 0?Ne.length:0,ce=ht.get(rt),Oe=_.state.lights;if(Ot===!0&&(it===!0||k!==P)){let on=k===P&&rt.id===R;Rt.setState(rt,k,on)}let Te=!1;rt.version===ce.__version?(ce.needsLights&&ce.lightsStateVersion!==Oe.state.version||ce.outputColorSpace!==jt||nt.isBatchedMesh&&ce.batching===!1||!nt.isBatchedMesh&&ce.batching===!0||nt.isBatchedMesh&&ce.batchingColor===!0&&nt.colorTexture===null||nt.isBatchedMesh&&ce.batchingColor===!1&&nt.colorTexture!==null||nt.isInstancedMesh&&ce.instancing===!1||!nt.isInstancedMesh&&ce.instancing===!0||nt.isSkinnedMesh&&ce.skinning===!1||!nt.isSkinnedMesh&&ce.skinning===!0||nt.isInstancedMesh&&ce.instancingColor===!0&&nt.instanceColor===null||nt.isInstancedMesh&&ce.instancingColor===!1&&nt.instanceColor!==null||nt.isInstancedMesh&&ce.instancingMorph===!0&&nt.morphTexture===null||nt.isInstancedMesh&&ce.instancingMorph===!1&&nt.morphTexture!==null||ce.envMap!==Wt||rt.fog===!0&&ce.fog!==Ct||ce.numClippingPlanes!==void 0&&(ce.numClippingPlanes!==Rt.numPlanes||ce.numIntersection!==Rt.numIntersection)||ce.vertexAlphas!==le||ce.vertexTangents!==he||ce.morphTargets!==re||ce.morphNormals!==pe||ce.morphColors!==Ce||ce.toneMapping!==Jt||ce.morphTargetsCount!==Pe)&&(Te=!0):(Te=!0,ce.__version=rt.version);let dn=ce.currentProgram;Te===!0&&(dn=xs(rt,tt,nt));let dr=!1,sn=!1,Vr=!1,ke=dn.getUniforms(),D=ce.uniforms;if(Ht.useProgram(dn.program)&&(dr=!0,sn=!0,Vr=!0),rt.id!==R&&(R=rt.id,sn=!0),dr||P!==k){Ht.buffers.depth.getReversed()&&k.reversedDepth!==!0&&(k._reversedDepth=!0,k.updateProjectionMatrix()),ke.setValue(H,"projectionMatrix",k.projectionMatrix),ke.setValue(H,"viewMatrix",k.matrixWorldInverse);let qe=ke.map.cameraPosition;qe!==void 0&&qe.setValue(H,ft.setFromMatrixPosition(k.matrixWorld)),Zt.logarithmicDepthBuffer&&ke.setValue(H,"logDepthBufFC",2/(Math.log(k.far+1)/Math.LN2)),(rt.isMeshPhongMaterial||rt.isMeshToonMaterial||rt.isMeshLambertMaterial||rt.isMeshBasicMaterial||rt.isMeshStandardMaterial||rt.isShaderMaterial)&&ke.setValue(H,"isOrthographic",k.isOrthographicCamera===!0),P!==k&&(P=k,sn=!0,Vr=!0)}if(nt.isSkinnedMesh){ke.setOptional(H,nt,"bindMatrix"),ke.setOptional(H,nt,"bindMatrixInverse");let on=nt.skeleton;on&&(on.boneTexture===null&&on.computeBoneTexture(),ke.setValue(H,"boneTexture",on.boneTexture,Ft))}nt.isBatchedMesh&&(ke.setOptional(H,nt,"batchingTexture"),ke.setValue(H,"batchingTexture",nt._matricesTexture,Ft),ke.setOptional(H,nt,"batchingIdTexture"),ke.setValue(H,"batchingIdTexture",nt._indirectTexture,Ft),ke.setOptional(H,nt,"batchingColorTexture"),nt._colorsTexture!==null&&ke.setValue(H,"batchingColorTexture",nt._colorsTexture,Ft));let Se=lt.morphAttributes;if((Se.position!==void 0||Se.normal!==void 0||Se.color!==void 0)&&Et.update(nt,lt,dn),(sn||ce.receiveShadow!==nt.receiveShadow)&&(ce.receiveShadow=nt.receiveShadow,ke.setValue(H,"receiveShadow",nt.receiveShadow)),rt.isMeshGouraudMaterial&&rt.envMap!==null&&(D.envMap.value=Wt,D.flipEnvMap.value=Wt.isCubeTexture&&Wt.isRenderTargetTexture===!1?-1:1),rt.isMeshStandardMaterial&&rt.envMap===null&&tt.environment!==null&&(D.envMapIntensity.value=tt.environmentIntensity),sn&&(ke.setValue(H,"toneMappingExposure",S.toneMappingExposure),ce.needsLights&&Lh(D,Vr),Ct&&rt.fog===!0&&bt.refreshFogUniforms(D,Ct),bt.refreshMaterialUniforms(D,rt,X,Y,_.state.transmissionRenderTarget[k.id]),lo.upload(H,Br(ce),D,Ft)),rt.isShaderMaterial&&rt.uniformsNeedUpdate===!0&&(lo.upload(H,Br(ce),D,Ft),rt.uniformsNeedUpdate=!1),rt.isSpriteMaterial&&ke.setValue(H,"center",nt.center),ke.setValue(H,"modelViewMatrix",nt.modelViewMatrix),ke.setValue(H,"normalMatrix",nt.normalMatrix),ke.setValue(H,"modelMatrix",nt.matrixWorld),rt.isShaderMaterial||rt.isRawShaderMaterial){let on=rt.uniformsGroups;for(let qe=0,Ii=on.length;qe<Ii;qe++){let Ji=on[qe];ge.update(Ji,dn),ge.bind(Ji,dn)}}return dn}function Lh(k,tt){k.ambientLightColor.needsUpdate=tt,k.lightProbe.needsUpdate=tt,k.directionalLights.needsUpdate=tt,k.directionalLightShadows.needsUpdate=tt,k.pointLights.needsUpdate=tt,k.pointLightShadows.needsUpdate=tt,k.spotLights.needsUpdate=tt,k.spotLightShadows.needsUpdate=tt,k.rectAreaLights.needsUpdate=tt,k.hemisphereLights.needsUpdate=tt}function Uh(k){return k.isMeshLambertMaterial||k.isMeshToonMaterial||k.isMeshPhongMaterial||k.isMeshStandardMaterial||k.isShadowMaterial||k.isShaderMaterial&&k.lights===!0}this.getActiveCubeFace=function(){return C},this.getActiveMipmapLevel=function(){return L},this.getRenderTarget=function(){return I},this.setRenderTargetTextures=function(k,tt,lt){let rt=ht.get(k);rt.__autoAllocateDepthBuffer=k.resolveDepthBuffer===!1,rt.__autoAllocateDepthBuffer===!1&&(rt.__useRenderToTexture=!1),ht.get(k.texture).__webglTexture=tt,ht.get(k.depthTexture).__webglTexture=rt.__autoAllocateDepthBuffer?void 0:lt,rt.__hasExternalTextures=!0},this.setRenderTargetFramebuffer=function(k,tt){let lt=ht.get(k);lt.__webglFramebuffer=tt,lt.__useDefaultFramebuffer=tt===void 0};let Nh=H.createFramebuffer();this.setRenderTarget=function(k,tt=0,lt=0){I=k,C=tt,L=lt;let rt=!0,nt=null,Ct=!1,Nt=!1;if(k){let Wt=ht.get(k);if(Wt.__useDefaultFramebuffer!==void 0)Ht.bindFramebuffer(H.FRAMEBUFFER,null),rt=!1;else if(Wt.__webglFramebuffer===void 0)Ft.setupRenderTarget(k);else if(Wt.__hasExternalTextures)Ft.rebindTextures(k,ht.get(k.texture).__webglTexture,ht.get(k.depthTexture).__webglTexture);else if(k.depthBuffer){let re=k.depthTexture;if(Wt.__boundDepthTexture!==re){if(re!==null&&ht.has(re)&&(k.width!==re.image.width||k.height!==re.image.height))throw new Error("WebGLRenderTarget: Attached DepthTexture is initialized to the incorrect size.");Ft.setupDepthRenderbuffer(k)}}let le=k.texture;(le.isData3DTexture||le.isDataArrayTexture||le.isCompressedArrayTexture)&&(Nt=!0);let he=ht.get(k).__webglFramebuffer;k.isWebGLCubeRenderTarget?(Array.isArray(he[tt])?nt=he[tt][lt]:nt=he[tt],Ct=!0):k.samples>0&&Ft.useMultisampledRTT(k)===!1?nt=ht.get(k).__webglMultisampledFramebuffer:Array.isArray(he)?nt=he[lt]:nt=he,B.copy(k.viewport),U.copy(k.scissor),G=k.scissorTest}else B.copy(yt).multiplyScalar(X).floor(),U.copy(Ut).multiplyScalar(X).floor(),G=pt;if(lt!==0&&(nt=Nh),Ht.bindFramebuffer(H.FRAMEBUFFER,nt)&&rt&&Ht.drawBuffers(k,nt),Ht.viewport(B),Ht.scissor(U),Ht.setScissorTest(G),Ct){let Wt=ht.get(k.texture);H.framebufferTexture2D(H.FRAMEBUFFER,H.COLOR_ATTACHMENT0,H.TEXTURE_CUBE_MAP_POSITIVE_X+tt,Wt.__webglTexture,lt)}else if(Nt){let Wt=tt;for(let le=0;le<k.textures.length;le++){let he=ht.get(k.textures[le]);H.framebufferTextureLayer(H.FRAMEBUFFER,H.COLOR_ATTACHMENT0+le,he.__webglTexture,lt,Wt)}}else if(k!==null&&lt!==0){let Wt=ht.get(k.texture);H.framebufferTexture2D(H.FRAMEBUFFER,H.COLOR_ATTACHMENT0,H.TEXTURE_2D,Wt.__webglTexture,lt)}R=-1},this.readRenderTargetPixels=function(k,tt,lt,rt,nt,Ct,Nt,jt=0){if(!(k&&k.isWebGLRenderTarget)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");return}let Wt=ht.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Nt!==void 0&&(Wt=Wt[Nt]),Wt){Ht.bindFramebuffer(H.FRAMEBUFFER,Wt);try{let le=k.textures[jt],he=le.format,re=le.type;if(!Zt.textureFormatReadable(he)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in RGBA or implementation defined format.");return}if(!Zt.textureTypeReadable(re)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in UnsignedByteType or implementation defined type.");return}tt>=0&&tt<=k.width-rt&&lt>=0&&lt<=k.height-nt&&(k.textures.length>1&&H.readBuffer(H.COLOR_ATTACHMENT0+jt),H.readPixels(tt,lt,rt,nt,te.convert(he),te.convert(re),Ct))}finally{let le=I!==null?ht.get(I).__webglFramebuffer:null;Ht.bindFramebuffer(H.FRAMEBUFFER,le)}}},this.readRenderTargetPixelsAsync=async function(k,tt,lt,rt,nt,Ct,Nt,jt=0){if(!(k&&k.isWebGLRenderTarget))throw new Error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");let Wt=ht.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Nt!==void 0&&(Wt=Wt[Nt]),Wt)if(tt>=0&&tt<=k.width-rt&&lt>=0&&lt<=k.height-nt){Ht.bindFramebuffer(H.FRAMEBUFFER,Wt);let le=k.textures[jt],he=le.format,re=le.type;if(!Zt.textureFormatReadable(he))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in RGBA or implementation defined format.");if(!Zt.textureTypeReadable(re))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in UnsignedByteType or implementation defined type.");let pe=H.createBuffer();H.bindBuffer(H.PIXEL_PACK_BUFFER,pe),H.bufferData(H.PIXEL_PACK_BUFFER,Ct.byteLength,H.STREAM_READ),k.textures.length>1&&H.readBuffer(H.COLOR_ATTACHMENT0+jt),H.readPixels(tt,lt,rt,nt,te.convert(he),te.convert(re),0);let Ce=I!==null?ht.get(I).__webglFramebuffer:null;Ht.bindFramebuffer(H.FRAMEBUFFER,Ce);let Jt=H.fenceSync(H.SYNC_GPU_COMMANDS_COMPLETE,0);return H.flush(),await sg(H,Jt,4),H.bindBuffer(H.PIXEL_PACK_BUFFER,pe),H.getBufferSubData(H.PIXEL_PACK_BUFFER,0,Ct),H.deleteBuffer(pe),H.deleteSync(Jt),Ct}else throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: requested read bounds are out of range.")},this.copyFramebufferToTexture=function(k,tt=null,lt=0){let rt=Math.pow(2,-lt),nt=Math.floor(k.image.width*rt),Ct=Math.floor(k.image.height*rt),Nt=tt!==null?tt.x:0,jt=tt!==null?tt.y:0;Ft.setTexture2D(k,0),H.copyTexSubImage2D(H.TEXTURE_2D,lt,0,0,Nt,jt,nt,Ct),Ht.unbindTexture()};let Ba=H.createFramebuffer(),Oh=H.createFramebuffer();this.copyTextureToTexture=function(k,tt,lt=null,rt=null,nt=0,Ct=null){Ct===null&&(nt!==0?(Js("WebGLRenderer: copyTextureToTexture function signature has changed to support src and dst mipmap levels."),Ct=nt,nt=0):Ct=0);let Nt,jt,Wt,le,he,re,pe,Ce,Jt,Ne=k.isCompressedTexture?k.mipmaps[Ct]:k.image;if(lt!==null)Nt=lt.max.x-lt.min.x,jt=lt.max.y-lt.min.y,Wt=lt.isBox3?lt.max.z-lt.min.z:1,le=lt.min.x,he=lt.min.y,re=lt.isBox3?lt.min.z:0;else{let Se=Math.pow(2,-nt);Nt=Math.floor(Ne.width*Se),jt=Math.floor(Ne.height*Se),k.isDataArrayTexture?Wt=Ne.depth:k.isData3DTexture?Wt=Math.floor(Ne.depth*Se):Wt=1,le=0,he=0,re=0}rt!==null?(pe=rt.x,Ce=rt.y,Jt=rt.z):(pe=0,Ce=0,Jt=0);let Pe=te.convert(tt.format),ce=te.convert(tt.type),Oe;tt.isData3DTexture?(Ft.setTexture3D(tt,0),Oe=H.TEXTURE_3D):tt.isDataArrayTexture||tt.isCompressedArrayTexture?(Ft.setTexture2DArray(tt,0),Oe=H.TEXTURE_2D_ARRAY):(Ft.setTexture2D(tt,0),Oe=H.TEXTURE_2D),H.pixelStorei(H.UNPACK_FLIP_Y_WEBGL,tt.flipY),H.pixelStorei(H.UNPACK_PREMULTIPLY_ALPHA_WEBGL,tt.premultiplyAlpha),H.pixelStorei(H.UNPACK_ALIGNMENT,tt.unpackAlignment);let Te=H.getParameter(H.UNPACK_ROW_LENGTH),dn=H.getParameter(H.UNPACK_IMAGE_HEIGHT),dr=H.getParameter(H.UNPACK_SKIP_PIXELS),sn=H.getParameter(H.UNPACK_SKIP_ROWS),Vr=H.getParameter(H.UNPACK_SKIP_IMAGES);H.pixelStorei(H.UNPACK_ROW_LENGTH,Ne.width),H.pixelStorei(H.UNPACK_IMAGE_HEIGHT,Ne.height),H.pixelStorei(H.UNPACK_SKIP_PIXELS,le),H.pixelStorei(H.UNPACK_SKIP_ROWS,he),H.pixelStorei(H.UNPACK_SKIP_IMAGES,re);let ke=k.isDataArrayTexture||k.isData3DTexture,D=tt.isDataArrayTexture||tt.isData3DTexture;if(k.isDepthTexture){let Se=ht.get(k),on=ht.get(tt),qe=ht.get(Se.__renderTarget),Ii=ht.get(on.__renderTarget);Ht.bindFramebuffer(H.READ_FRAMEBUFFER,qe.__webglFramebuffer),Ht.bindFramebuffer(H.DRAW_FRAMEBUFFER,Ii.__webglFramebuffer);for(let Ji=0;Ji<Wt;Ji++)ke&&(H.framebufferTextureLayer(H.READ_FRAMEBUFFER,H.COLOR_ATTACHMENT0,ht.get(k).__webglTexture,nt,re+Ji),H.framebufferTextureLayer(H.DRAW_FRAMEBUFFER,H.COLOR_ATTACHMENT0,ht.get(tt).__webglTexture,Ct,Jt+Ji)),H.blitFramebuffer(le,he,Nt,jt,pe,Ce,Nt,jt,H.DEPTH_BUFFER_BIT,H.NEAREST);Ht.bindFramebuffer(H.READ_FRAMEBUFFER,null),Ht.bindFramebuffer(H.DRAW_FRAMEBUFFER,null)}else if(nt!==0||k.isRenderTargetTexture||ht.has(k)){let Se=ht.get(k),on=ht.get(tt);Ht.bindFramebuffer(H.READ_FRAMEBUFFER,Ba),Ht.bindFramebuffer(H.DRAW_FRAMEBUFFER,Oh);for(let qe=0;qe<Wt;qe++)ke?H.framebufferTextureLayer(H.READ_FRAMEBUFFER,H.COLOR_ATTACHMENT0,Se.__webglTexture,nt,re+qe):H.framebufferTexture2D(H.READ_FRAMEBUFFER,H.COLOR_ATTACHMENT0,H.TEXTURE_2D,Se.__webglTexture,nt),D?H.framebufferTextureLayer(H.DRAW_FRAMEBUFFER,H.COLOR_ATTACHMENT0,on.__webglTexture,Ct,Jt+qe):H.framebufferTexture2D(H.DRAW_FRAMEBUFFER,H.COLOR_ATTACHMENT0,H.TEXTURE_2D,on.__webglTexture,Ct),nt!==0?H.blitFramebuffer(le,he,Nt,jt,pe,Ce,Nt,jt,H.COLOR_BUFFER_BIT,H.NEAREST):D?H.copyTexSubImage3D(Oe,Ct,pe,Ce,Jt+qe,le,he,Nt,jt):H.copyTexSubImage2D(Oe,Ct,pe,Ce,le,he,Nt,jt);Ht.bindFramebuffer(H.READ_FRAMEBUFFER,null),Ht.bindFramebuffer(H.DRAW_FRAMEBUFFER,null)}else D?k.isDataTexture||k.isData3DTexture?H.texSubImage3D(Oe,Ct,pe,Ce,Jt,Nt,jt,Wt,Pe,ce,Ne.data):tt.isCompressedArrayTexture?H.compressedTexSubImage3D(Oe,Ct,pe,Ce,Jt,Nt,jt,Wt,Pe,Ne.data):H.texSubImage3D(Oe,Ct,pe,Ce,Jt,Nt,jt,Wt,Pe,ce,Ne):k.isDataTexture?H.texSubImage2D(H.TEXTURE_2D,Ct,pe,Ce,Nt,jt,Pe,ce,Ne.data):k.isCompressedTexture?H.compressedTexSubImage2D(H.TEXTURE_2D,Ct,pe,Ce,Ne.width,Ne.height,Pe,Ne.data):H.texSubImage2D(H.TEXTURE_2D,Ct,pe,Ce,Nt,jt,Pe,ce,Ne);H.pixelStorei(H.UNPACK_ROW_LENGTH,Te),H.pixelStorei(H.UNPACK_IMAGE_HEIGHT,dn),H.pixelStorei(H.UNPACK_SKIP_PIXELS,dr),H.pixelStorei(H.UNPACK_SKIP_ROWS,sn),H.pixelStorei(H.UNPACK_SKIP_IMAGES,Vr),Ct===0&&tt.generateMipmaps&&H.generateMipmap(Oe),Ht.unbindTexture()},this.initRenderTarget=function(k){ht.get(k).__webglFramebuffer===void 0&&Ft.setupRenderTarget(k)},this.initTexture=function(k){k.isCubeTexture?Ft.setTextureCube(k,0):k.isData3DTexture?Ft.setTexture3D(k,0):k.isDataArrayTexture||k.isCompressedArrayTexture?Ft.setTexture2DArray(k,0):Ft.setTexture2D(k,0),Ht.unbindTexture()},this.resetState=function(){C=0,L=0,I=null,Ht.reset(),zt.reset()},typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}get coordinateSystem(){return bi}get outputColorSpace(){return this._outputColorSpace}set outputColorSpace(t){this._outputColorSpace=t;let e=this.getContext();e.drawingBufferColorSpace=Ae._getDrawingBufferColorSpace(t),e.unpackColorSpace=Ae._getUnpackColorSpace()}};var{abs:Pa,floor:Ia,min:Sh,max:kg,sin:RE,cos:PE}=Math,Yf=Object.freeze({start:6,run:.32,rise:.165,count:216,extent:160});function Bg(i){let{start:t,run:e,rise:n,count:r}=Yf;return i<t?0:n*Sh(r,1+Ia((i-t)/e+1e-10))}var Dr=.125,uo=-12,Mh=84,fo=-9,wh=9,ai=1+(Mh-uo)/Dr,xh=1+(wh-fo)/Dr,jn,$f=i=>(i=Sh(1,kg(0,i)),i*i*(3-2*i));function bh(i,t,e){let n=Math.imul(i,374761393)+Math.imul(t,668265263)+e*31;return n=Math.imul(n^n>>>13,1274126177),((n^n>>>16)>>>0)/4294967296}function Eh(i,t){let e=Ia(t/.75),n=i+(e&1)*.5,r=Ia(n),s=n-r-.5,a=(t/.75-e-.5)*.75,l=bh(r,e,5),u=bh(r,e,1),h=Sh(.5-Pa(s),.375-Pa(a));return{row:e,col:r,s,t:a,wear:l,shade:u,lip:h}}function IE(){jn=new Float32Array(ai*xh);for(let t=0;t<xh;t++)for(let e=0;e<ai;e++){let n=uo+e*Dr,r=fo+t*Dr,{s,t:a,wear:l,shade:u,col:h,row:d,lip:f}=Eh(n,r),p=bh(h,d,17)-.5,g=bh(h,d,88)-.5,x=l<.09?-.17:l>.91?.158:.012+.13*(u-.5),b=x+.089*(p*s+g*a)-.052*(s*s+a*a),y=$f((kg(Pa(n),Pa(r))-3.55)/1.9)*$f(Sh(n-uo,Mh-n,r-fo,wh-r)),_=.047*RE(1.7*n-.71*r)*PE(1.35*r+.18*n),w=$f(f/(Pa(x)>.1?.375:.25));jn[t*ai+e]=y*(_-.015+(b+.015)*w)}function i(t,e,n){let r=jn[t],s=jn[e],a=jn[n],l=r-s,u=a-s,h=l*l+u*u,d=.79*Dr;if(h<=d*d)return;let f=d/Math.sqrt(h),p=(r+s+a)*(1-f)/3;jn[t]=p+r*f,jn[e]=p+s*f,jn[n]=p+a*f}for(let t=0;t<4;t++)for(let e=0;e<xh-1;e++)for(let n=0;n<ai-1;n++){let r=e*ai+n;i(r,r+1,r+ai+1),i(r,r+ai,r+ai+1)}}function zg(i,t){if(i<=uo||i>=Mh||t<=fo||t>=wh)return 0;jn||IE();let e=(i-uo)/Dr,n=(t-fo)/Dr,r=Ia(e),s=Ia(n),a=e-r,l=n-s,u=s*ai+r,h=jn[u],d=jn[u+ai+1];return a>=l?h*(1-a)+jn[u+1]*(a-l)+d*l:h*(1-l)+jn[u+ai]*(l-a)+d*a}var Vg=Object.freeze({step:Dr,x0:uo,x1:Mh,y0:fo,y1:wh,nx:ai,ny:xh});var{sin:Fr,cos:Lr,min:DE,max:FE,abs:Hg,sign:LE}=Math,UE=(i,t,e,n,r,s,a)=>({kind:"solid",x:i,y:t,z:e,rx:n,ry:r,h:s,part:a});function Da(i,t,e){if(i==="village")for(let n=-8;n<14;n++)for(let r of[-1,1])e(n*6.73,r*(26+Fr(n*7)*1.5),0,6.3+Lr(n*3.7),n%3===0?1:0),n%3!==0&&e(n*6.9,r*32.8,0,8.4,3);if(i==="track")for(let n=-10;n<26;n++)e(n*4.1,46.5+.4*Fr(4*n),0,3.3+.9*Lr(17*n),n%2?0:3);if(["pavers","steps","slalom"].includes(i))for(let n=-8;n<16;n++)for(let r of[-1,1]){let s=n*5.55,a=r*(18+2*Fr(n));e(s,a,t(s,a),5+1.6*Lr(n),n%2?1:3)}}function jf(i,t,e){if(i==="ridge")for(let n of[-1,1])for(let r=-18;r<=27;r++){let s=r*3.1+1.08*Lr(r*6.53),a=n*(18+4*Fr(r*134+n));e(s,a,t(s,a),7+2.6*Fr(7*r+n))}}function Zf(i,t,e){if(i==="valley")for(let n of[-1,1])for(let r=-6;r<=11;r++){let s=r*8.8+1.1+Fr(98*r),a=n*(18+2*Lr(73*r+n));e(s,a,t(s,a)-1,5.9+.9*Fr(r),4.5,10.5+3.5*Lr(67*r+n)),r%2===0&&e(s,a+n*5,2,4,4,14.5+3.5*Lr(15*r+n))}}function Jf(i,t,e){if(!(i!=="valley"&&i!=="ridge"))for(let n of[-1,1])for(let r=-7;r<=13;r++){let s=r*6.36+1.13*Fr(17*r+n),a=n*(7.6+.91*Lr(31*r+n));e(s,a,t(s,a),1.44,.91,.32)}}function Kf(i,t){if(i.key==="ridge")for(let e of[-1,1])for(let n=-2;n<=6;n++){let r=n*12,s=e*5.55,a=i.height(r,s);i.obstacles.some(l=>Hg(l.x-r)<l.rx&&Hg(l.y-s)<l.ry)||t(r,s,a)}}var Qf=33;function Gg(i){let{key:t,height:e,obstacles:n}=i,r=[],s=(...u)=>r.push(UE(...u));function a(u,h,d,f){let p=f/5.4;s(u+.23*p,h,d+1.65*p,2.32*p,2.42*p,4.68*p,"canopy")}function l(u,h,d,f){let p=f/5.4;s(u+.23*p,h,d,2.32*p,2.42*p,6.33*p,"grove")}for(let u of n){let{x:h,y:d,z:f,kind:p,h:g}=u,x=LE(d);switch(p){case"tree":a(h,d,f,g);break;case"pine":s(h,d,f+g*.145,g*.246,g*.246,g*.87,"needles");break;case"lamp":t==="crossing"?s(h,d,g-.54,.67,.2,.54,"lamp head"):s(h,d-x*1.05,g-.08,.18,1.11,.66,"lamp arm");break;case"house":s(h,d-x*4.99,f,1.06,.53,3.06,"porch");break;case"rail":{let b=f,y=f;for(let _=-7;_<=7;_++){let w=e(h+_*1.065,d);b=DE(b,w),y=FE(y,w)}u.z=b-.04,u.h=y+.95-u.z;break}case"crag":{u.z=f-2,u.h=g+2;break}}}if(Da(t,e,l),jf(t,e,(u,h,d,f)=>s(u,h,d,f*.246,f*.246,f*1.015,"forest pine")),Zf(t,e,(u,h,d,f,p,g)=>s(u,h,d-2,f,p,g+2,"outcrop")),Jf(t,e,(u,h,d,f,p,g)=>s(u,h,d-.32,f,p,g+.32,"scree")),Kf(i,(u,h,d)=>s(u,h,d,.066,.066,.86,"post")),t==="track"){let u=Qf;s(28.5,21.75+u,0,76,4.9,5.01,"grandstand"),s(28.5,21.18+u,4.9,76,5.5,3.62,"stadium roof");for(let h=-10;h<26;h++)h%3||s(h*4.1+.18,10.5+u,0,.39,.72,.99,"hurdle");for(let h=-1;h<=2;h++){let d=h*40+15;s(d,28+u,0,.145,.145,14.2,"tower"),s(d,28+u,13.93,1.63,.2,1.13,"floodlights")}}return n.concat(r)}var{min:Wg,max:td,abs:Xg,sin:ed,cos:NE,floor:gR}=Math;function qg(i,t,e){let{start:n,run:r,rise:s,count:a}=t,l=[],u=[],h=[],d=[],f=new qt;function p(S,A,C,L,I=1){let R=l.length/3;f.set(A).multiplyScalar(I);for(let P=0;P<4;P++){let[B,U,G]=S[P];l.push(B,U,G),u.push(f.r,f.g,f.b),h.push(U*.44,(P===0||P===3?C:L)*.44)}d.push(R,R+1,R+2,R,R+2,R+3)}let g=(S,A,C,L,I,R,P)=>p([[S,L,C],[A,L,C],[A,I,C],[S,I,C]],R,S,A,P),x=(S,A,C,L,I,R)=>p([[S,C,A-s],[S,C,A],[S,L,A],[S,L,A-s]],I,A-s,A,R),b=9,y=t.extent,_=t.extent;g(-160,n,0,-b,b,11843507);for(let S of[-1,1]){let A=S<0?-y:b,C=S<0?-b:y;g(-160,n,0,A,C,9017704)}for(let S=0;S<a;S++){let A=n+r*S,C=(S+1)*s,L=S===a-1?_:n+(S+1)*r,I=.975+.04*i.rng();for(let R of[-1,1]){let P=R<0?-y:b,B=R<0?-b:y;g(A,L,C,P,B,9280360,I),x(A,C,P,B,6446662,I)}x(A,C,-b,b,8751493,I),g(A,A+.027,C,-b,b,S%12===0?15312181:14802893),g(A+.027,A+.036,C,-b,b,6580585),g(A+.036,A+.056,C,-b,b,12895933),g(A+.056,A+.064,C,-b,b,7633272);for(let R=0;R<8;R++){let P=-b+R*2.25;g(A+.064,L,C,P,P+.009,7830904),g(A+.064,L,C,P+.009,P+2.25,12566969,I+.043*(i.rng()-.5))}}let w=new Ue;w.setAttribute("position",new oe(l,3)),w.setAttribute("uv",new oe(h,2)),w.setAttribute("color",new oe(u,3)),w.setIndex(d),w.computeVertexNormals();let E=new Ie(w,new yn({map:e,vertexColors:!0}));E.name="Stone stairway",E.receiveShadow=!0,i.root.add(E)}function OE(i){let n=new Uint8Array(393216);for(let s=0;s<384;s++)for(let a=0;a<256;a++){let l=(a+.5)/256,u=1.5*(s+.5)/384,{s:h,t:d}=Eh(l,u),f=.088+.012*ed(33*l+22*u),p=Xg(h)-.5+f,g=Xg(d)-.375+f,x=f-Math.hypot(td(0,p),td(0,g))-Wg(td(p,g),0)+.005*ed(68*l+17*u)+.003*NE(47*u-30*l),b=(i()-.5)*24+4*ed(40*l+67*u),y=x<.012?75+b:x<.029?174+b:x<.05?239+b:220+b,_=(s*256+a)*4;n[_]=n[_+1]=n[_+2]=Wg(255,y),n[_+3]=255}let r=new Cr(n,256,384,xn);return r.wrapS=r.wrapT=Tr,r.generateMipmaps=!0,r.magFilter=Tn,r.minFilter=oi,r.anisotropy=4,r.needsUpdate=!0,r}function $g(i,{height:t,paving:e}){let{step:n,x0:r,y0:s,x1:a,y1:l,nx:u,ny:h}=e,d=new Ue,f=new Float32Array(u*h*3),p=new Float32Array(f.length),g=new Float32Array(u*h*2),x=[],b=new qt,y=new qt(13677202),_=new qt(8689049),w=new qt(6575688);for(let C=0;C<h;C++)for(let L=0;L<u;L++){let I=L+C*u,R=r+L*n,P=s+C*n,B=t(R,P),{wear:U,shade:G,lip:W}=Eh(R,P);b.copy(_).lerp(y,G),U<.09&&B<-.04&&b.lerp(w,.75);let $=W<.05?.69:1;b.multiplyScalar($*(1+B*1.37+(.5-i.rng())*.085)),p[3*I]=b.r,p[3*I+1]=b.g,p[3*I+2]=b.b,f[3*I]=R,f[3*I+1]=P,f[3*I+2]=B,g[2*I]=R,g[2*I+1]=P/1.5,L<u-1&&C<h-1&&x.push(I,I+1,I+u+1,I,I+u+1,I+u)}d.setAttribute("position",new en(f,3)),d.setAttribute("color",new en(p,3)),d.setAttribute("uv",new en(g,2)),d.setIndex(x),d.computeVertexNormals();let E=new Ie(d,new yn({map:OE(i.rng),vertexColors:!0}));E.name="Weathered cobbles",E.receiveShadow=!0,i.root.add(E);let S=new yn({color:8886374});function A(C,L,I,R){let P=new Ie(new Ai(I,R),S);P.position.set(C,L,0),P.receiveShadow=!0,i.root.add(P)}A((r-150)/2,0,150+r,300),A((a+150)/2,0,150-a,300);for(let C of[-1,1])A((r+a)/2,C*(150+l)/2,a-r,150-l)}var{PI:mo,sin:Ur,cos:Fa,min:nd,max:id,floor:jg,abs:Th,exp:kE}=Math,po=(...i)=>new K(...i),Yg=(...i)=>new Le(...i);function La(i=9837){return()=>(i=Math.imul(i,1664525)+1013904223>>>0,i/4294967296)}function rd(i,t=192){let e=new Uint8Array(t*t*4);for(let r=0;r<e.length;r+=4){let s=229+51*(i()-.5);e[r]=e[r+1]=e[r+2]=s,e[r+3]=255}let n=new Cr(e,t,t,xn);return n.needsUpdate=!0,n.wrapS=n.wrapT=Tr,n.generateMipmaps=!0,n.anisotropy=4,n.magFilter=Tn,n.minFilter=oi,n}function Zg(i,t){let e=La(),n=new qt,r=new si,s=po(),a=po(),l=po(0,0,1),u=new Map,h=Yg(),d=new Cn,f={box:()=>new Ar,rod:()=>new ls(.5,.5,1,10).rotateX(mo/2),taper:()=>new ls(.16,.5,1,7).rotateX(mo/2),ball:()=>new pa(.5),crown:()=>new ma(.5,1),cone:()=>new fa(.5,1,8).rotateX(mo/2)};function p(A,C,L,I,R,P,B,U,G,W=!0){let $=A+(W?"":"0");u.has($)||u.set($,{shape:f[A](),casts:W,items:[]}),typeof G=="number"?r.setFromAxisAngle(l,G):G?.isQuaternion?r.copy(G):G?r.setFromEuler(d.set(...G)):r.identity(),h.compose(a.set(C,L,I),r,s.set(R,P,B)),u.get($).items.push([h.clone(),n.set(U).clone()])}function g(){let A=new yn({side:Mi});for(let[C,{shape:L,casts:I,items:R}]of u){let P=new aa(L,A,R.length);R.forEach(([B,U],G)=>{P.setMatrixAt(G,B),P.setColorAt(G,U)}),P.name=C,P.receiveShadow=!0,P.castShadow=I,i.add(P)}u.clear()}function x(...A){p("box",...A)}function b(A,C,L,I,R,P,B,U=!0){p("rod",A,C,L,2*I,2*I,R,P,B,U)}function y(A,C,L,I,R=!0){let P=po(...C).sub(po(...A)),B=P.length(),U=new si().setFromUnitVectors(l,P.normalize());b((A[0]+C[0])/2,(A[1]+C[1])/2,(A[2]+C[2])/2,L,B,I,U,R)}function _(A,C,L,I=5.4,R=0){let P=I/5.4,B=[7508806,7504959,10268226,7576930][R%4],U=new qt(B);b(A,C,L+1.55*P,.15*P,3.1*P,6704441);for(let G=0;G<4;G++){let W=G*mo*2/3,$=(G===3?0:.93)*P,q=(2.5+e()*.7)*P,Y=A+Fa(W)*$,X=C+Ur(W)*$,j=L+(G===3?4.6:3.37+e()*.25)*P;G<3&&y([A,C,L+1.85*P],[Y,X,j],.089*P,7821119),p("ball",Y,X,j,q,q,q*1.07,U.clone().multiplyScalar(G===3?1.32:.84+G*.12),W)}}let w=[];function E(A,C,L,I,R,P,B=[0,0,0],U="#fff",G="#11404a"){w.push({text:A,x:C,y:L,z:I,w:R,h:P,rotation:B,fg:U,bg:G})}function S(){if(!w.length||typeof document>"u")return;let A=new Map;for(let Y of w){let X=[Y.text,Y.fg,Y.bg].join("|");A.has(X)||A.set(X,A.size),Y.i=A.get(X)}let C=8,L=192,I=Math.ceil(A.size/C),R=document.createElement("canvas");R.width=C*L,R.height=I*L;let P=R.getContext("2d"),B=[],U=[],G=[];w.forEach(({text:Y,x:X,y:j,z:et,w:yt,h:Ut,rotation:pt,fg:It,bg:Ot,i:it},ot)=>{let ft=it%C,kt=jg(it/C),Mt=Math.round(L*.07);P.fillStyle=Ot,P.fillRect(ft*L,kt*L,L,L),P.fillStyle=It,P.font="bold 130px Arial,sans-serif",P.textAlign="center",P.textBaseline="middle",P.fillText(Y,L*(ft+.5),L*(kt+.55),L-2*Mt);let dt=Yg().makeRotationFromEuler(new Cn(...pt));for(let[H,ae]of[[0,0],[1,0],[1,1],[0,1]]){let Xt=po((H-.5)*yt,(ae-.5)*Ut,0).applyMatrix4(dt);B.push(Xt.x+X,Xt.y+j,Xt.z+et),U.push((ft+.006+H*.988)/C,1-(kt+.994-ae*.988)/I)}let Dt=ot*4;G.push(Dt,Dt+1,Dt+2,Dt,Dt+2,Dt+3)});let W=new Ue;W.setAttribute("position",new oe(B,3)),W.setAttribute("uv",new oe(U,2)),W.setIndex(G);let $=new la(R);$.colorSpace=wn,$.anisotropy=4;let q=new Ei({map:$,side:Rn,transparent:!0,alphaTest:.2});i.add(new Ie(W,q))}return{root:i,key:t,rng:e,instance:p,box:x,rod:b,line:y,tree:_,flush:()=>{g(),S()},sign:E}}function Jg(i,t,e,n){let r=e==="empty",s=e==="valley",a=e==="ridge",l=r?14277855:s?15917512:a?13952236:14412270;i.background=new qt(l),i.fog=new sa(l,s?.021:a?.012:.017);let u=new va(16186367,s?14592892:12826782,1.49);u.position.set(0,0,1);let h=new xa(16773596,2.01),d=globalThis.matchMedia?.("(pointer: coarse)").matches?1024:1536;h.castShadow=!0,h.shadow.mapSize.set(d,d),Object.assign(h.shadow.camera,{left:-14,right:14,top:14,bottom:-14,near:.5,far:48}),h.shadow.camera.updateProjectionMatrix(),h.shadow.bias=-19e-5,h.shadow.normalBias=.012,t.add(h,h.target,u);let f=new Si;if(t.add(f),r)return h.color.set(16777215),u.color.set(16777215),u.groundColor.set(14277081),{sun:h,horizon:f};let p=new ga(142,40,24).rotateX(mo/2),g=[],x=p.attributes.position;for(let y=0;y<x.count;y++){let _=new qt(l).lerp(new qt(s?6526901:6593475),nd(1,id(0,x.getZ(y)/75)));g.push(_.r,_.g,_.b)}p.setAttribute("color",new oe(g,3)),f.add(new Ie(p,new Ei({side:fn,fog:!1,vertexColors:!0,depthWrite:!1})));let b=La(97);for(let y=0;y<2;y++){let _=[],w=[],E=[],A=(e==="crossing"||e==="steps"?125:82)-19*y,C=new qt(s?11434843:a?5798022:5666907);for(let I=0;I<232;I++){let R=I*2*mo/232,P=A+b()*6,B=(1.6+.45*Ur(5*R)+.26*Fa(9*R)+.21*Ur(18*R)+.18*b())*(a?16:s?9:4)*(1-y*.43);for(let U=0;U<4;U++){let G=U===0?-7:U===1?B*.56:U===2?B*.83:B,W=P*(.72+U*.09);_.push(W*Fa(R),W*Ur(R),G);let $=(a&&G>23?new qt(15529462):C.clone()).multiplyScalar(.8+.12*U+b()*.15);w.push($.r,$.g,$.b)}for(let U=0;U<3;U++){let G=I*4+U,W=(I+1)%232*4+U;E.push(G,W,W+1,G,W+1,G+1)}}let L=new Ue;L.setAttribute("position",new oe(_,3)),L.setAttribute("color",new oe(w,3)),L.setIndex(E),f.add(new Ie(L,new Ei({vertexColors:!0,side:Rn})))}return{sun:h,horizon:f}}function Kg(i,t){let{key:e,height:n,flat:r}=t;if(e==="empty"){let w=new Ie(new Ai(4200,4200),new yn({color:11908533}));return w.name="Empty plane",w.receiveShadow=!0,i.root.add(w),w}if(t.stairs)return qg(i,t.stairs,rd(i.rng));if(t.paving)return $g(i,t);let s=e==="valley",a=e==="ridge",l=La(7783),u=new qt(s?14266496:a?9807454:8167777),h=new qt(s?9986883:10129783),d=r?300:180,f=r?96:720,p=r?96:160,g=new Ai(d,d,f,p),x=g.attributes.position,b=[];for(let w=0;w<x.count;w++){let E=x.getX(w),S=p*.5-jg(w/(f+1)),A=r?x.getY(w):Math.sign(S)*(Th(S)<=40?Th(S)*.25:10+(Th(S)-40)*2);x.setY(w,A),g.attributes.uv.setY(w,.5+A/d);let C=n(E,A);x.setZ(w,C-(r?.025:0));let L=u.clone(),I=1+.039*Ur(.56*E-A)+.04*Fa(A*1.1+E*.07)+l()*.035;if(s||a){let R=Th(A-1.65*Ur(E*.14)),P=.23+.18*Ur(.71*E-.46*A)+.12*Ur(.83*A+.51*E)+l()*.108;a&&(P+=.36*kE(-.039*A*A)),s&&(P+=id(0,nd(.5,(R-4.6)*.06))),L.lerp(h,nd(1,id(0,P))),I+=.08*Fa(.12*E+.34*A)-l()*.085}L.multiplyScalar(I),b.push(L.r,L.g,L.b)}let y=rd(l);y.repeat.set(d/5,d/5),g.setAttribute("color",new oe(b,3)),g.computeVertexNormals();let _=new Ie(g,new yn({vertexColors:!0,map:y}));_.receiveShadow=!0,i.root.add(_)}function Nr(i,t,e,n,r,s,a,l=4){let u=rd(i.rng,256);u.repeat.set(r/l,s/l);let h=new Ie(new Ai(r,s),new yn({color:a,map:u}));h.position.set(t,e,n),h.receiveShadow=!0,i.root.add(h)}var{PI:go,sin:BE}=Math,Je=15657436,Ch=2312531,vs=8688020,ji=3686211,Ah=4020834,zE=14842416;function Qg(i,t){let{box:e,tree:n,sign:r}=i,s=(a,l,u,h,d=Je,f=.005)=>e(a,l,f,u,h,.002,d,0,!1);Nr(i,0,0,0,272,12,11554615);for(let a of[-1,1]){Nr(i,0,a*6.9,-.009,272,1.8,12237229);for(let l=-24;l<=48;l++)s(l*2.4,a*6.9,.022,1.76,8947326,-.006);s(0,a*5.93,272,.11,15460825)}for(let a=0;a<=8;a++)s(0,1.31*(a-4),272,.046);for(let a=0;a<8;a++){let l=(a-3.5)*1.31;r(String(8-a),-.68,l,.012,.75,.88,[0,0,-go/2],"#fff7e2","rgba(0,0,0,0)");for(let u=-3;u<=10;u++)s(u*10+4,l+.63,.09,.21,(u+a)%3===0?14857534:6268851,.009)}for(let a of[-10,0,.24,50,100])s(a,0,.07,10.52);for(let a=-4;a<=12;a++){let l=a*10;s(l,5.63,1.33,.51,Ch,.009),r(l+" m",l,5.63,.013,1.14,.41,[0,0,0])}Da(t.key,t.height,n),VE(i)}function VE(i){let t=Qf,e=(l,u,...h)=>i.box(l,u+t,...h),n=(l,u,...h)=>i.rod(l,u+t,...h),r=(l,u,h,...d)=>i.sign(l,u,h+t,...d),s=([l,u,h])=>[l,u+t,h],a=(l,u,...h)=>i.line(s(l),s(u),...h);for(let l=-2;l<=5;l++){let u=l*19;e(u,24,1.6,18.9,3.3,3.2,6847613),e(u,17.15,.46,18.95,.42,.96,4875105),e(u,16.92,.74,18.99,.08,.07,14201694);for(let h=0;h<8;h++){let d=17.9+h*.85,f=1.01+h*.49;e(u,d,f-.42,18.9,.91,.88,8557460);for(let p of[-1,1])for(let g=0;g<3;g++){let x=u+p*(1.83+g*2.53),b=[3038308,2578270,3699831,10138285][(g+((l+h)%4===0?2:h))%4];e(x,d,f+.12,2.43,.54,.16,b),e(x,d+.27,f+.32,2.43,.1,.43,b)}}for(let h of[-1,1]){let d=u+h*8.7;n(d,24,4,.13,8,4346457),a([d,23.68,5],[d,18,8.08],.076,vs),a([d,23.68,5],[d,23.68,7.64],.092,vs)}e(u,21.2,7.95,18.84,10.8,.22,11646126,[-.067,0,0]),e(u,15.84,8.27,18.9,.16,.39,3166557),e(u,15.78,8.46,18.98,.15,.072,15454088),r(l%2?"OPILIO":"TRACK",u,16.9,.43,3.1,.47,[go/2,0,0],"#eff5eb","#27494d")}for(let l=-10;l<26;l++){let u=l*4.1;if(l%3===0){let h=10.5;for(let d of[-1,1])e(u+.19,h+d*.67,.04,.72,.055,.066,ji),n(u,h+d*.67,.48,.021,.9,vs);e(u,h,.93,.05,1.43,.11,16053229);for(let d=-1;d<=1;d++)e(u-.002,h+d*.46,.93,.06,.21,.105,Ch)}}for(let l=-1;l<=2;l++){let u=l*40+15;n(u,28,7.1,.14,14.2,vs);for(let h=0;h<2;h++)for(let d=-2;d<=2;d++)e(u+d*.66,28,14.2+h*.57,.6,.32,.54,5923686),e(u+d*.66,27.82,14.2+h*.57,.5,.03,.42,16248531)}}function HE(i,t){let{x:e,y:n,wall:r,roof:s}=t,a=Math.sign(n),{box:l,rod:u,line:h}=i;l(e,n,1.71,7.4,8.3,3.42,r),l(e,n,.24,7.5,8.4,.52,12102041),l(e,n,3.36,7.56,8.4,.17,Je);for(let f=0;f<6;f++)l(e,n,3.5+f*.28,7.5-(f+.5)*1.18,8.24,.3,r);for(let f of[-1,1]){l(e+f*1.99,n,4.26,4.51,8.96,.18,s,[0,f*.45,0]),l(e+f*1.99,n-a*4.5,4.25,4.51,.13,.24,Je,[0,f*.45,0]),l(e+f*3.97,n,3.29,.1,8.96,.13,Je);for(let p of[-1,1]){let g=e+p*3.71;l(g,n+f*1.98,1.95,.1,1.7,1.53,Je),l(g+p*.06,n+f*1.98,1.95,.051,1.53,1.33,Ah),l(g+p*.09,n+f*1.98,1.95,.05,.067,1.37,Je)}}let d=n-a*4.15;l(e,n,5.18,.2,9,.14,s),l(e-2.36,n+2,4.63,.78,.72,2.11,10776408),l(e-2.36,n+2,5.73,.88,.82,.14,ji);for(let f of[-1,1]){let p=e+f*2.1;l(p,d,1.87,1.89,.15,1.66,Je),l(p,d-a*.098,1.89,1.69,.08,1.41,Ah),l(p,d-a*.146,1.88,.058,.06,1.45,Je),l(p,d-a*.151,1.88,1.72,.055,.058,Je),l(p,d-a*.157,1.04,2,.31,.105,Je)}l(e,d,1.33,1.26,.25,2.58,Je),l(e,d-a*.136,1.3,1.09,.08,2.45,4677205),l(e,d-a*.186,1.93,.72,.05,.75,Ah),l(e+.38,d-a*.2,1.16,.05,.065,.12,15186778),l(e,d-a*.52,.127,2,.99,.25,11906720),l(e,d-a*.57,2.87,2.12,1.55,.11,s,[a*.15,0,0]);for(let f of[-1,1])u(e+f*.91,d-a*.98,1.47,.052,2.8,Je);l(e,d-a*1.8,.002,1.39,2.99,.002,14538953,0,!1)}function GE(i,t){let{x:e,y:n,rx:r,ry:s,h:a,paint:l}=t,{box:u,rod:h}=i,d=Math.sign(n);u(e,n,.57,4.23,1.76,.59,l),u(e-d*.12,n,.86,3.95,1.7,.18,l),u(e,n,1.116,2*r-.34,2*s-.18,.56,Ah),u(e,n,a-.055,2*r,2*s,.11,l);for(let f of[-1,1]){let p=n+f*.785;for(let g of[-1,1]){let x=e+g*1.39;h(x,p,.34,.337,.156,2370093,[go/2,0,0]),h(x,p+f*.082,.34,.18,.03,vs,[go/2,0,0]),u(e+g*2.1,n+f*.58,.62,.11,.42,.22,g===d?16314305:12265243),u(e+g*(r-.17),p-f*.095,1.12,.1,.066,.59,l)}u(e-d*.21,p-f*.084,1.12,.105,.06,.56,ji),u(e-d*1.28,p-f*.084,1.12,.076,.06,.56,l),u(e,p-f*.108,a-.021,2*r-.37,.047,.04,ji),u(e+d*.8,p+f*.032,.97,.26,.14,.145,l),u(e+f*2.11,n,.39,.114,1.6,.132,ji)}u(e+d*2.125,n,.61,.065,.73,.16,ji),u(e+d*2.15,n,.52,.03,.4,.112,Je)}function WE(i,t){let{x:e,y:n,shirt:r}=t,{instance:s,rod:a,line:l}=i,u=BE(e)>0?12155987:14921089;s("ball",e,n,1.665,.28,.27,.335,u),s("ball",e,n,1.773,.294,.276,.162,4797994),a(e,n,1.47,.073,.21,u),s("ball",e,n,1.176,.364,.51,.715,r);for(let h of[-1,1]){let d=[e,n+h*.1,.96],f=[e+.1*h+.08,n+h*.12,.535],p=[e+.22*h,n+h*.12,.119];l(d,f,.101,Ch),l(f,p,.07,Ch),s("ball",p[0]+.056,p[1],.099,.341,.16,.134,ji);let g=[e,n+h*.18,1.37],x=[e-.14*h,n+h*.255,1.08],b=[e-.28*h+.1,n+h*.26,.867];l(g,x,.077,r),l(x,b,.052,u),s("ball",...b,.11,.11,.152,u)}}function t0(i,t){let{box:e,rod:n,line:r,sign:s,tree:a}=i,l=6844275,u=13814719;Nr(i,0,0,0,232,12.7,l);for(let d of[-60,-20,20,60])Nr(i,d,0,.002,10.5,151,l);let h=(d,f,p,g,x=Je,b=.009)=>e(d,f,b,p,g,.002,x,0,!1);for(let d=-2;d<=2;d++){let f=d*40;for(let p of[-1,1]){h(f,.103*p,28,.094,15971656),h(f,4*p,28,.084),e(f,p*7.5,.003,29.25,2.14,.004,u,0,!1),e(f,p*6.39,.006,29.34,.218,.005,Je,0,!1);for(let x=-7;x<=7;x++)h(f+x*2,p*7.5,.019,2.18,11643293,.008);let g=f+p*13.53;h(g-p*.84,-3*p,.27,5.92);for(let x=0;x<10;x++)h(g,-5.42+x*1.2,1.27,.49);h(f+20+.103*p,p*24,.094,32,15971656);for(let x=0;x<9;x++)h(f+20-4.66+x*1.16,p*7.28,.53,1.29)}}for(let d of t.obstacles){let{kind:f,x:p,y:g,h:x}=d;switch(f){case"house":HE(i,d);break;case"car":GE(i,d);break;case"tree":a(p,g,0,x,d.season);break;case"person":WE(i,d);break;case"lamp":n(p,g,x*.5,.089,x,ji),r([p,g,x],[p,g-Math.sign(g)*1.78,x+.52],.058,ji),e(p,g-Math.sign(g)*1.78,x+.49,.36,.75,.113,vs),e(p,g-Math.sign(g)*1.78,x+.42,.33,.72,.03,Je);break;case"drum":e0(i,p,g,0,x,1);break}}Da(t.key,t.height,a)}function e0(i,t,e,n,r,s){let{rod:a}=i;a(t,e,n+r/2,s*.95,r,zE);for(let l of[.27,.59,.85])a(t,e,n+r*l,s*.98,r*.098,Je);for(let l of[.043,.965])a(t,e,n+r*l,s,r*.07,ji)}function n0(i,t){let{box:e,rod:n,tree:r,sign:s,line:a}=i,l=6911865;if(t.key==="slalom"){Nr(i,0,0,0,206,18.6,l);for(let u=-20;u<45;u++)e(u*2.5,0,.005,1.3,.055,.002,Je,0,!1);for(let u of[-1,1])e(0,u*8.39,.005,200,.085,.002,Je,0,!1)}for(let u of t.obstacles){let{x:h,y:d,z:f,h:p,kind:g}=u;if(g==="pylon")e0(i,h,d,0,p,.62),s(String(u.id),h,d-.622,1.157,.54,.44,[go/2,0,0]);else if(g==="rail"){for(let x=-3;x<=3;x++){let b=h+x*2.13,y=t.height(b,d);n(b,d,y+.4,.082,.83,5135198);for(let _ of[.22,.75]){let w=b-1.065,E=b+1.065;a([w,d,t.height(w,d)+_],[E,d,t.height(E,d)+_],.045,vs)}}s(h+" m",h,d-.09,f+.65,1.25,.55,[go/2,0,0])}}Da(t.key,t.height,r)}function i0(i,t,e=!1){let{rx:n,ry:r,z:s,x:a,y:l,h:u}=t,{rng:h,root:d}=i,f=new qt(e?13140821:8752007),p=[],g=[];function x(E,S,A,C){p.push(...E,...S,...A);for(let L=0;L<3;L++)g.push(f.r*C,f.g*C,f.b*C)}let b=[[-1,-1],[-.59,-1],[.17,-1],[.91,-1],[1,-1],[1,-.81],[1,.17],[1,.86],[1,1],[.72,1],[-.21,1],[-.83,1],[-1,1],[-1,.68],[-1,-.12],[-1,-.76]],y;for(let[E,S,A]of[[-.5,.04,.52],[.37,.01,.84],[.43,.052,.63],[.48,.017,.62],[.79,.008,.92],[.83,.032,.65],[.89,.009,.78],[1,0,1.02]]){let C=b.map(([L,I])=>{let R=E===1?1:1-S*(.48+h()*1.08);return[n*L*R,r*I*R,u*(E+(E===1?0:.03*(h()-.5)))]});if(y)for(let L=0;L<C.length;L++){let I=(L+1)%C.length,R=A*(.89+h()*.17);x(y[L],y[I],C[I],R),x(y[L],C[I],C[L],R*1.05)}y=C}for(let E=0;E<b.length;E++)x(y[E],y[(E+1)%b.length],[n*.26,-r*.38,u],1.09+h()*.085);let _=new Ue;_.setAttribute("position",new oe(p,3)),_.setAttribute("color",new oe(g,3)),_.computeVertexNormals();let w=new Ie(_,new yn({vertexColors:!0}));w.position.set(a,l,s),w.name="Stone ledge",w.castShadow=w.receiveShadow=!0,d.add(w)}var{sin:sd,cos:od,PI:Ph,abs:ad,min:cd,max:o0,pow:ld,floor:Rh,sign:a0}=Math,r0=(i,t=.69)=>a0(i)*ld(ad(i),t);function XE(i,t){let{rng:e,root:n}=i,r=[],s=[],a=new qt;function l(d,f,p,g,x=1){r.push(...d,...f,...p),a.copy(g).multiplyScalar(x);for(let b=0;b<3;b++)s.push(a.r,a.g,a.b)}function u(d,f,p,g,x,b,y=!1,_={x:d,y:f,z:p,rx:g,ry:x,h:b}){let w=(Y,X)=>ad(Y)<.8*X?Y:a0(Y)*X*(.8+.2*Math.tanh(5*(ad(Y)/X-.8))),E=(Y,X,j)=>[_.x+w(Y-_.x,_.rx),_.y+w(X-_.y,_.ry),o0(_.z-2,cd(_.z+_.h,j))],S=y?8:11,A=e()*.66-.33,C=od(A),L=sd(A),I=.25+e()*.26,R=(e()-.5)*.135,P=.51+e()*.21,B=new qt(t?[12943701,13014899,12881769,11428160][Rh(e()*4)]:[8751490,7700349,9997440][Rh(e()*3)]),U=[];for(let Y=0;Y<S;Y++){let X=(Y+.29*(e()-.5))*2*Ph/S;U.push([r0(od(X),P)*g*(1+e()*.15),r0(sd(X),P)*x*(1+e()*.15),e()-.5])}let G=t?cd(y?5:9,2+Rh(b*1.31)):1;function W(Y,X,j){return U.map(([et,yt,Ut])=>{let pt=et*X+j*g,It=yt*X,Ot=pt*C-It*L,it=pt*L+It*C;return E(d+Ot,f+it,p+b*(Y+.06*Ut)+R*Ot+.052*it)})}let $=W(-.42,1.12,0),q=[];for(let Y=0;Y<G;Y++){let X=(Y+1)/G,j=1-X*X*X*I+(e()-.5)*.078,et=(e()-.5)*.059;q.push([W(X-.09/G,j,et),.84+e()*.24]),t?q.push([W(X-.033/G,j*.966,et),1.06],[W(X,j*.944,et),.66]):q.push([W(X,j*.77,et),1.06])}for(let[Y,X]of q){for(let j=0;j<S;j++){let et=(j+1)%S,yt=X*(.94+e()*.103);l($[j],$[et],Y[et],B,yt),l($[j],Y[et],Y[j],B,yt*1.012)}$=Y}for(let Y=0;Y<S;Y++)l($[Y],$[(Y+1)%S],E(d,f,p+b),B,1.12)}function h(){let d=new Ue;d.setAttribute("position",new oe(r,3)),d.setAttribute("color",new oe(s,3)),d.computeVertexNormals();let f=new Ie(d,new yn({vertexColors:!0}));f.castShadow=!0,f.receiveShadow=!0,f.name="Jointed outcrops",n.add(f)}return{rock:u,bake:h}}function s0(i,t,e,n,r){let{instance:s,rod:a,rng:l}=i;a(t,e,n+r*.38,.031*r,r*.76,7362115);let u=new qt([3561539,3628620,4418390,5008719][Rh(l()*4)]);for(let h=0;h<4;h++){let d=r*(.49-h*.081);s("cone",t,e,n+r*(.389+h*.149),d,d,r*(.48-.043*h),u.clone().multiplyScalar(.9+h*.105),l()*Ph)}}function qE(i,t,e){let{rng:n,root:r}=i,s=[],a=[];for(let h of[-1,1])for(let d=0;d<(e?280:550);d++){let f=(n()-.36)*138,p=h*(3.8+ld(n(),1.73)*11.5),g=new qt(e?[8557141,11442768,9338177][d%3]:[7637570,9411648,6649665][d%3]),x=t.height(f,p)-.035,b=(e?.13:.07)+n()*(e?.55:.25);for(let y=0;y<12;y++){let _=n()*Ph*2,w=od(_)*b,E=sd(_)*b,S=n()*.65,A=.5+n()*.45;s.push(f+S*w-E*.105,p+S*E+w*.105,x,f+S*w+E*.105,p+S*E-w*.105,x,f+w*(S+.29),p+E*(S+.29),x+A*b);for(let C of[.63,.59,1.68])a.push(g.r*C,g.g*C,g.b*C)}}let l=new Ue;l.setAttribute("position",new oe(s,3)),l.setAttribute("color",new oe(a,3));let u=new Ie(l,new Ei({side:Rn,vertexColors:!0}));u.name="Grass tufts",r.add(u)}function c0(i,t){let{rng:e,instance:n,box:r,rod:s}=i,{obstacles:a,height:l}=t,u=t.key==="valley",{rock:h,bake:d}=XE(i,u);for(let f of a){let{kind:p,x:g,y:x,z:b,h:y,rx:_,ry:w}=f;if(p==="pine"&&s0(i,g,x,b,y),p==="stone"&&i0(i,f,u),p==="crag"){h(g,x,b,_,w,y,!1,f);for(let E=0;E<3;E++){let S=g+(e()-.5)*_*1.6,A=x+(e()-.5)*w*1.7;h(S,A,l(S,A),_*(.14+.27*e()),w*.38,y*(.26+e()*.43),!0,f)}}}Zf(t.key,l,(...f)=>h(...f,!0)),jf(t.key,l,(...f)=>s0(i,...f)),Jf(t.key,l,(f,p,g,x,b,y)=>{for(let _=0;_<18;_++){let w=.11+.42*ld(e(),4),E=e()*Ph*2,S=f+(e()*2-1)*(x-w),A=p+(e()*2-1)*(b-w),C=o0(g-y+w*.5,cd(g+y-w*.5,l(S,A))),L=u?[10249543,13406294,14199928,11370071][_%4]:[9080704,8749687,11251876][_%3];n("ball",S,A,C,w*1.8,w*1.3,w,L,E,!1)}}),Kf(t,(f,p,g)=>{s(f,p,g+.375,.044,.75,8934968),s(f,p,g+.69,.05,.096,15847271),r(f,p,g+.803,.092,.092,.096,7356965)}),qE(i,t,u),d()}var{PI:Na,sin:l0,abs:$E}=Math,ci=6846848,Pi=2634811,Ua=3560290,YE=2106923,u0=14828594,Or=16052446,vo=16364338,f0=12368561,Ih=2502709,h0=[12404027,4225936,15197656,3950926,13094353,2250104,14984761,8472135,7111538,10399413,3894369,15723747,5335420,11117461],Oa=3.46,jE=7.12,_o=3,Dh=i=>jE+i*Oa+(i>=4?_o:0),fr=(Dh(3)+Dh(4))*.5,Nn=(i,t,e,n,r,s,a=0,l=0)=>i.box(t,e,a+.003,n,r,.003,s,l,!1);function d0(i){let t=La(2122);for(let e=0;e<8;e++){let n=e<4?-1:1;for(let r of[-1,1]){let s=0;for(let a=0;a<9;a++){let l=a>=2&&a<8&&t()<.165,u=l?4.2:a?1.98+.41*t():2.27,h=l?1.22:a?.91+.12*t():1.01,d=a?r*(s+u+.46+.86*t()):r*2.5+.23*l0(13.77*e);s=$E(d)+u;let f=Dh(e)+(a<2?0:(t()-.5)*.36),p=l?3.45:a?1.28+.22*t():1.36+.08*l0(e*123+(r<0?-1:0)),g=h0[Math.floor(t()*h0.length)];l?i("solid",f,d,h,u,p,{part:"lorry",dir:n,body:g}):i("car",f,d,h,u,p,{dir:n,body:g,style:(e*13+a*3+r+1)%5})}}}for(let e of[-1,1]){let n=fr+e*(_o*.5+Oa*2);for(let r of[-1,1]){let s=fr+r*(_o*.5+Oa*4+1.98);i("solid",s,e*48,.28,37.5,.86,{part:"barrier"});for(let a=0;a<4;a++)i("tree",s+r*(3.9+t()*1.8),e*(13+a*13+t()*3),.19,.19,4.8+t()*2,{variant:a})}i("solid",fr,e*47,.28,38,.86,{part:"barrier"});for(let r of[12,38,64])i("lamp",fr,e*r,.22,.22,8.9);for(let r of[-1,1])i("solid",n+r*7.98,e*18,.165,.165,6.7,{part:"post"});i("solid",n,e*18,8.15,.43,2.88,{z:5.78,part:"gantry",dir:e})}}function p0(i,t,e,n){let{x:r,y:s,rx:a,dir:l}=t;for(let u of e)for(let h of[-1,1]){let d=s+u*l;i.rod(r+h*(a-.13),d,n,n,.232,YE,[0,Na/2,0]),i.rod(r+h*(a-.018),d,n,n*.64,.025,13949141,[0,Na/2,0]),i.rod(r+h*(a-.007),d,n,n*.34,.012,ci,[0,Na/2,0])}}function ZE(i,t){let{x:e,y:n,rx:r,ry:s,h:a,body:l,style:u,dir:h}=t,{box:d}=i,f=2*r,p=2*s,g=a-.1,x=(b,y,_,w,E,S)=>d(e,n+b*h,y,_,w,E,S);p0(i,t,[-s+.78,s-.78],.333),x(0,.38,f-.28,p-.13,.26,Pi),x(0,.606,f-.1,p-.05,.428,l),x(0,.82,f-.085,p-.07,.075,Ih),x(0,(g+.82)/2,f-.24,p-.245,g-.82,u===4?l:Ua),x(0,a-.05,f,p,.1,l),x(s-.123,(g+.82)/2,f-.255,.045,g-.825,Ua),x(s-.02,.36,f-.2,.038,.113,Pi),x(-s+.02,.36,f-.2,.038,.113,Pi),x(s-.013,.57,.84,.024,.206,Pi),x(s-.018,.819,f-.08,.03,.04,5858154),x(-s+.022,.723,f-.22,.031,.073,Pi);for(let b of[-1,1])x(b*(s-.009),.487,.392,.015,.113,b>0?Or:vo);for(let b of[-1,1]){for(let y of[-1,1])d(e+b*(r-.36),n+y*h*(s-.016),.636,.388,.03,.143,y<0?u0:16774859),d(e+b*(r-.137),n+y*(s-.146),(g+.82)/2,.072,.106,g-.82,l);for(let y of[s-.91,-.22,-s+.81])d(e+b*(r-.12),n+y*h,(g+.82)/2,.054,.087,g-.82,Pi);d(e+b*(r-.095),n+h*(s-.76),.906,.16,.194,.114,l),d(e+b*(r-.22),n+h*(s-.8),.81,.33,.247,.038,Ih),d(e+b*(r-.057),n-.23*h,.58,.018,.021,.34,ci);for(let y of[-.93,.04])d(e+b*(r-.047),n+y*h,.72,.028,.196,.043,ci);u===4&&(d(e+b*(r-.12),n+h*(s-.723),(g+.82)/2,.043,1.044,g-.841,Ua),d(e+b*(r-.11),n-.72*h,.975,.058,1.72,.105,Or)),(u===3||u===4)&&Nn(i,e+b*(r-.13),n,.039,p-.7,Pi,a)}Nn(i,e,n+h*(s-.51),f-.29,.806,Ua,a),Nn(i,e,n+h*(s-.248),f-.35,.065,5403522,a+.003),Nn(i,e,n-h*(s-.345),f-.33,.474,Ih,a),(u===0||u===2)&&(Nn(i,e,n-.14*h,f-.46,p-2.35,Ih,a),Nn(i,e,n-.13*h,f-.5,.091,l,a+.003))}function JE(i,t){let{x:e,y:n,rx:r,ry:s,h:a,body:l,dir:u}=t,{box:h}=i,d=2*r,f=n-1.18*u;p0(i,t,[-s+.68,-s+1.63,s-1.01],.463),h(e,n,.74,d-.36,2*s-.16,.32,Pi),h(e,f,a*.5+.45,d-.12,2*s-2.36,a-.9,14803156),h(e,n+u*(s-1.13),1.584,d-.15,2.18,2.17,l),h(e,n+u*(s-.87),2.046,d-.108,1.705,.828,Ua),h(e,n+u*(s-.027),1.07,d-.49,.049,.65,Pi),h(e,n+u*(s-1.11),2.71,d-.13,2.14,.12,l);for(let p of[-1,1]){let g=e+p*(r-.059);h(g,f,2.29,.078,5.98,.416,l),h(g,f,1.93,.078,5.98,.089,ci);for(let x=-3;x<=3;x++)h(g,f+x*.85,2.18,.057,.03,2.46,ci);h(e+p*.84,n+u*(s-.03),.97,.42,.054,.17,Or),h(e+p*.85,n-u*(s-.031),.89,.492,.057,.14,u0)}}function KE(i,t){let{box:e}=i,{x:n,y:r,ry:s}=t,a=2*s;e(n,r,.147,.56,a,.294,9867136),e(n,r,.5,.322,a,.717,f0);for(let u=-s+.18;u<s;u+=4.25){e(n,r+u,.506,.34,.027,.7,ci);for(let h of[-1,1])e(n+h*.169,r+u,.674,.024,.23,.143,vo)}let l=r-Math.sign(r)*(s-.009);e(n,l,.52,.34,.017,.653,Pi);for(let u=0;u<3;u++)e(n,l-Math.sign(r)*.005,.254+u*.233,.323,.008,.102,vo)}function QE(i,t){let{x:e,y:n,h:r}=t,{rod:s,box:a}=i;s(e,n,r/2,.078,r,ci),s(e,n,.54,.201,1.08,Pi),s(e,n,.67,.205,.355,vo),a(e,n,r-.08,1.29,.338,.16,ci);for(let l of[-1,1])a(e+l*.436,n,r-.192,.403,.303,.066,Or)}function tT(i,t){let{x:e,y:n,dir:r}=t,{box:s,sign:a}=i,l=n-.419*r,u=[Na/2,r===1?0:Na,0];for(let h of[5.92,6.64])s(e,n,h,16.3,.32,.16,ci);for(let h=-10;h<=10;h++){let d=e+h*.738;s(d,n,6.28,.083,.13,.94,ci,[0,(-1)**h*.727,0])}for(let h of[-1,1]){let d=e+h*r*3.55,f=h<0;s(d,n-.22*r,7.29,6.72,.36,2.61,Or);let p=f?"#214048":"#126353",g=f?"#ffb437":"#f7f7e7";a(f?"QUEUE  AHEAD":r===1?"Millbrook":"Rock Valley",d,l,7.763,6.57,1.507,u,g,p),a(f?"ALL LANES   \u2022   STOP":r===1?"\u2193   NORTH   \u2193":"\u2193   SOUTH   \u2193",d,l,6.537,6.57,.948,u,g,p);for(let x=-2;x<=2;x++)s(d+x*1.36,n+.022*r,7.3,.071,.141,2.58,ci)}}function m0(i,t){Nr(i,fr,0,0,36,200,6252653);for(let e=0;e<8;e++){let n=Dh(e);for(let r of[-1,1])Nn(i,n+r*.736,0,.39,198,5923688,-.001);if(e!==3&&e!==7)for(let r=-11;r<=11;r++)Nn(i,n+.5*Oa,8*r,.115,3.07,Or)}Nn(i,fr,0,_o,198,8486771,-.001);for(let e of[-1,1]){let n=fr+e*(4*Oa+.5*_o);Nn(i,n,0,.14,198,Or),Nn(i,fr+e*(.5*_o-.09),0,.145,198,vo,.003);for(let r=-16;r<=16;r++)Nn(i,n+e*1.59,6*r,.086,5.91,f0),Nn(i,n+e*1.04,6*r,.088,3.97,Or);for(let r=-8;r<=8;r++)Nn(i,fr+e*.689,r,1.39,.18,vo,.003,e*.536)}for(let e of t.obstacles)e.kind==="car"?ZE(i,e):e.part==="lorry"?JE(i,e):e.part==="barrier"?KE(i,e):e.part==="gantry"?tT(i,e):e.part==="post"?i.rod(e.x,e.y,e.h*.5,.159,e.h,ci):e.kind==="lamp"?QE(i,e):e.kind==="tree"&&i.tree(e.x,e.y,0,e.h,e.variant)}var hd={empty:"Empty plane",track:"Test track",village:"Millbrook",valley:"Rock Valley",ridge:"Alpine ridge",slalom:"Pylon slalom",steps:"Steps",pavers:"Pavers",crossing:"Blocked freeway"},{sin:Pn,cos:_0,min:eT,max:v0,abs:Fh}=Math,y0=i=>(i=eT(1,v0(0,i)),i*i*(3-2*i)),g0=(i,t)=>y0((v0(Fh(i),Fh(t))-3.5)/5);function nT(i){return i==="valley"?(t,e)=>g0(t,e)*(.55*Pn(.153*t+.073*e)+.15*Pn(.39*t+.19*e)+.08*_0(.87*e)+.08*Pn(.85*t-.91*e)+1.25*y0((Fh(e-1.8*Pn(.12*t))-4.8)/12)):i==="ridge"?(t,e)=>g0(t,e)*(1.42*Pn(t*.15+.08*e)+.51*Pn(e*.19+t*.06)+.24*Pn(.32*t-.42*e)+.13*Pn(.71*t+.21*e)):i==="steps"?Bg:i==="pavers"?zg:()=>0}function iT(i,t){let e=[],n=(r,s,a,l,u,h,d={})=>{let f=t(s,a);e.push({x:s,y:a,rx:l,ry:u,z:f,h,kind:r,...d})};if(i==="crossing"&&d0(n),i==="village"){let r=[12866873,4618636,15384662,7243864,13882824];for(let s of[-1,1])for(let a=-4;a<=7;a++){let l=a*10+(a%2?1:-1);[20,60,-20].some(u=>Fh(l-u)<7)||(n("house",l,s*15.4,4.09,4.58,5.81,{wall:[15850432,11781308,10204091,14267548,15325613][(a+8+s)%5],roof:(a+s)%3===0?11426108:5465713}),n("tree",l+3,s*9.8,.19,.19,4.6,{season:(a+5+s)%3}))}for(let[s,a]of[-24,-10,4,12,26,42,52,71].entries())n("car",a,(s%2?1:-1)*5.16,2.17,.89,1.45,{paint:r[s%r.length]});for(let[s,a]of[-7,0,7,12,24,33,38,53].entries())n("person",a,(s%3===0?1:-1)*7.65,.45,.34,1.86,{shirt:r[(s+2)%5]});for(let[s,a]of[-12,12,28,50,69].entries())n("lamp",a,(s%2?-1:1)*6.85,.105,.105,5.55);n("drum",38,1.65,1,1,3)}if(i==="ridge"||i==="valley"){let r=i==="valley";for(let s=-6;s<=12;s++)for(let a of[-1,1]){let l=6.2*s+1.25*Pn(s*91+a*5),u=a*(9.8+1.8*Pn(34*s+a))+1.3*Pn(.11*l),h=(r?5:1.7)*(1+.54*Pn(s*16+a*4));(r||s%3!==1)&&n("crag",l,u,2.85+.55*_0(s),2.12+.3*Pn(s),h),!r&&s%2===0&&n("pine",l+2.2,u+a*2.7,.29,.29,7+2*Pn(s+a))}for(let[s,a,l,u]of[[-12,2,2],[36,1.5,2.1],[48,-2.2,r?.85:1.35,r],[66,.5,2.8]])n(u?"stone":"crag",s,a,1.45,1.28,l);r&&(n("stone",55.5,-2.9,1.12,.87,.5),n("stone",62,-2.9,1.32,1.04,.63))}if(i==="slalom")for(let r=-4;r<=9;r++){let s=r*9.15+1,a=r>3?2.7*Pn(r*1.61):5.8*(r%2?1:-1);n("pylon",s,a,.62,.62,2.8,{id:r+5}),r>3&&n("pylon",s,a>0?6.7:-6.7,.62,.62,2.8,{id:r+5})}if(i==="steps"||i==="pavers"||i==="slalom")for(let r=-2;r<=5;r++)for(let s of[-1,1])n("rail",r*15,s*9.2,7.51,.13,.85);return e}function UR(i="track",t=!1){if(!Object.hasOwn(hd,i))throw Error("Unknown course "+i);let e=nT(i),n=iT(i,e);t&&i==="village"&&(n.find(l=>l.kind==="car"&&l.x===26).x=31);let r=["empty","track","village","slalom","crossing"].includes(i),s={key:i,narrow:t,label:hd[i],flat:r,height:e,obstacles:n};i==="steps"&&(s.stairs=Yf),i==="pavers"&&(s.paving=Vg);let a={...s,obstacles:Gg({...s,obstacles:n.map(l=>({...l}))})};return a.mount=l=>{let u=new Si;u.name=hd[i],l.add(u);let h=Zg(u,i),{sun:d,horizon:f}=Jg(l,u,i,h),p=Kg(h,a);i==="track"?Qg(h,s):i==="village"?t0(h,s):i==="crossing"?m0(h,s):i==="ridge"||i==="valley"?c0(h,s):i!=="empty"&&n0(h,s),h.flush();function g(w=0,E=0){let S=i==="steps"?e(w,E):0;i==="empty"&&p.position.set(w,E,0),f.position.set(w*.98,E*.98,S),d.target.position.set(w,E,S),d.position.set(w-7,E-10,S+16)}g();let x=l.fog,b=l.background,y={depth:new qt(661283),classes:new qt(529435)},_="";return g.layer=w=>{if(_===w)return;_=w;let E=w==="world";for(let S of u.children)!S.isLight&&S!==d.target&&(S.visible=E);l.fog=E?x:null,l.background=E?b:y[w]},g.dispose=()=>{u.removeFromParent();let w=new Set,E=new Set;u.traverse(S=>{S.material&&w.add(S.material),S.geometry&&E.add(S.geometry),S.isInstancedMesh&&S.dispose()});for(let S of E)S.dispose();for(let S of w)S.map?.dispose(),S.dispose();d.shadow.dispose()},g},a}export{ie as a,He as b,Bn as c,Ms as d,xe as e,Fn as f,Dn as g,pn as h,nc as i,ti as j,To as k,ee as l,cn as m,Ke as n,Ao as o,Co as p,fi as q,Ro as r,Jd as s,di as t,sc as u,ou as v,lp as w,dp as x,jr as y,Ki as z,Po as A,cT as B,sp as C,We as D,Qr as E,fc as F,vc as G,u1 as H,vu as I,pc as J,Us as K,zp as L,Vp as M,iA as N,ym as O,fn as P,Rn as Q,Ir as R,wn as S,x1 as T,me as U,si as V,K as W,De as X,Wi as Y,Le as Z,nn as _,qt as $,Ei as aa,en as ba,oe as ca,Ue as da,Ie as ea,Ar as fa,Ti as ga,En as ha,Si as ia,Ku as ja,aa as ka,cl as la,tf as ma,ha as na,ef as oa,ls as pa,nf as qa,Ai as ra,rf as sa,ga as ta,sf as ua,of as va,yn as wa,ll as xa,cf as ya,ya as za,uf as Aa,vh as Ba,Dg as Ca,hd as Da,UR as Ea};
/*! Bundled license information:

three/build/three.core.js:
three/build/three.module.js:
  (**
   * @license
   * Copyright 2010-2025 Three.js Authors
   * SPDX-License-Identifier: MIT
   *)
*/

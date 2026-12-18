var{abs:ui,sin:$r,cos:Yr,hypot:GE,min:pr,max:wo,PI:zd,sqrt:Wh,atan2:Ss,acos:Vd}=Math,WE=zd*2,ie=.002,Je=3.1,Qn=1.6,ec=4.75,ye=.052,Li=.32,Fn=2.04,Dn=1.71,pn=2.53,Qa=["L1","L2","L3","L4","R4","R3","R2","R1"],ti=[2600,10500,6800,3200],Hd=[30,240,120,60],Eo=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],te=(i,t,e)=>wo(t,pr(e,i)),an=i=>[0,1,2,3,4,5,6,7].filter(t=>i>>t&1),Ke=Qa.map((i,t)=>(t+.5)*zd/4),To=Ke.map(Yr),Ao=Ke.map($r);function fi(i,t,e,n,r,s=0){let a=t*To[i]+e*Ao[i]-Li,l=e*To[i]-t*Ao[i],u=Wh(a*a+l*l),h=te(.07+.52*(u-2.85),-.64,1.1),d=-Wh(pn*pn-h*h),f=u-h,m=n-d,g=(f*f+m*m-Fn*Fn-Dn*Dn)/(2*Fn*Dn),x=-Vd(te(g,-.998,.998)),b=Ss(m,f)-Ss(Dn*$r(x),Fn+Dn*Yr(x));return r[s]=Ss(l,a),r[s+1]=b,r[s+2]=x,r[s+3]=Ss(d,h)-b-x,pr(1-g,.95-ui(r[s]))}function Co(i,t=0){let e=1/0;for(let n=0;n<4;n++)e=pr(e,i[t+n]-Eo[n][0],Eo[n][1]-i[t+n]);return e}var Xh=()=>0,qh='<geom type="plane" size="0 0 .1"/>',Gh=new WeakMap;function kd(i){if(!i||typeof i!="object")return{height:Xh,ground:qh,obstacles:"",asset:""};if(Gh.has(i))return Gh.get(i);let t={key:i.key,ground:qh,asset:"",height:Xh},e=(n,r)=>i.height(n,r);if(i.height&&!i.stairs&&!i.flat&&!["track","flat","village","slalom"].includes(i.key)){let r=i.paving?1+180/i.paving.step:721,s=180/(r-1),a=new Float32Array(r*r),l=0,u=0;for(let h=0;h<r;h++)for(let d=0;d<r;d++){let f=e(d*s-90,h*s-90);if(!Number.isFinite(f))throw Error("Invalid terrain height");a[h*r+d]=f,l=pr(l,f),u=wo(u,f)}if(u-l>1e-5){let h=u-l;for(let d=0;d<a.length;d++)a[d]=(a[d]-l)/h;t.asset='<hfield name="terrain" size="'+[90,90,h,.4].join(" ")+'" nrow="'+r+'" ncol="'+r+'"/>',t.ground='<geom type="hfield" hfield="terrain" pos="0 0 '+l+'"/>',t.init=d=>d.hfield_data.set(a),t.height=e,t.span=90,t.spacing=s}}if(t.surfaceKinds=["ground",...(i.obstacles||[]).map(n=>n.kind||"solid")],t.obstacles=(i.obstacles||[]).map(({x:n,y:r,rx:s,ry:a,z:l,h:u})=>{let h=l??(i.height?e(n,r):0);if(![n,r,s,a,h,u].every(Number.isFinite)||pr(s,a,u)<=0)throw Error("Invalid obstacle");return'<geom type="box" size="'+[s,a,u/2].join(" ")+'" pos="'+[n,r,h+u/2].join(" ")+'"/>'}).join(""),i.stairs){let{start:n,run:r,rise:s,count:a,extent:l=160}=i.stairs;t.height=e;for(let u=0;u<a;u++){let h=n+u*r,d=u===a-1?l:n+(u+1)*r,f=(u+1)*s;t.obstacles+='<geom type="box" size="'+[(d-h)/2,l,f/2].join(" ")+'" pos="'+[(h+d)/2,0,f/2].join(" ")+'"/>',t.surfaceKinds.push("ground")}}return Gh.set(i,t),t}function Bd(i,t,e){let n=Qa[i],r=(s,a,l)=>'<joint name="'+n+s+'" axis="'+a+'" range="'+l+'" armature="'+(t?0:e[s])+'" damping="'+(t?12:30)+'"/>';return'<body name="'+n+'" '+(t?"":'pos="'+[Li*To[i],Li*Ao[i],0].join(" ")+'" euler="0 0 '+Ke[i]+'"')+">"+(t?"<freejoint/>":r(0,"0 0 1","-.95 .95")+r(1,"0 -1 0","-.60 2.05"))+'<geom type="capsule" size=".035" fromto="0 0 0 2.04 0 0" mass="3.5"/><geom type="sphere" size=".066" pos="2.04 0 0" mass="3.25"/><body pos="2.04 0 0">'+r(2,"0 -1 0","-2.95 -.11")+'<geom type="capsule" size=".023" fromto="0 0 0 1.71 0 0" mass="3"/><geom type="sphere" size=".051" pos="1.71 0 0" mass="2.5"/><body pos="1.71 0 0">'+r(3,"0 -1 0","-2.80 .75")+'<geom type="capsule" size=".016" fromto="0 0 0 2.47 0 0" mass="2.5"/><geom name="pad'+i+'" type="sphere" size=".052" pos="2.53 0 0" mass=".875"/></body></body></body>'}function hx(i,t=0,e=Hd,n={}){let r=an(i),s=an(t);return typeof n=="string"&&(n={ground:n}),`<mujoco model="Opilio 10"><compiler angle="radian" autolimits="true"/>
 <option timestep=".002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="5" iterations="36"/>
 <default><geom condim="3" friction=".85 .004 .0001" solref=".032 1" solimp=".85 .96 .006"/></default>
 <asset>${n.asset||""}</asset>
 <worldbody>${n.ground||qh}
 <body name="hull" pos="0 0 3.1"><freejoint/><geom type="ellipsoid" size=".395 .335 .185" mass="123.75"/><geom type="sphere" size=".052" pos="0 0 -.275" mass="1.25"/>
 ${r.map(a=>Bd(a,!1,e)).join("")}</body>
 ${s.map(a=>Bd(a,!0,e)).join("")}${n.obstacles||""}</worldbody>
 <contact>${s.map(a=>'<exclude body1="hull" body2="'+Qa[a]+'"/>').join("")}</contact>
 <actuator>${r.map(a=>ti.map((l,u)=>'<motor joint="'+Qa[a]+u+'" ctrlrange="-'+l+" "+l+'"/>').join("")).join("")}</actuator>
 </mujoco>`}var ux=new Set(["car","stone","slab","roof","step"]),fx=["upper link","upper hinge","middle link","lower hinge","lower link","pad"],dx=i=>({i,stillSince:null,settled:!1,links:[0,1,2].map(()=>({pos:[0,0,0],quat:[1,0,0,0]}))}),tc=class i{constructor(t,e=255,n=Ke.map(s=>[3.17*Yr(s),3.17*$r(s)]),r={}){this.M=t,this.q=new Float64Array(39),this.v=new Float64Array(38),this.u=new Float64Array(32),this.fz=new Float64Array(8),this.fit=Array.from({length:8},()=>[0,0,0]),this.t=0,this.loose=0,this.clip=this.contacts=0,this.fault="",this.arm=r.arm||Hd,this.scale=r.scale||1,this.world=r.world&&Array.isArray(r.world.obstacles)?kd(r.world):r.world??kd(r.course),this.height=this.world.height||Xh,this.extra=r.extra||0,this.hipHeight=te(r.hipHeight??Je,Qn,ec);let s=r.x??0,a=r.y??0,l=r.z??this.hipHeight+this.extra+this.height(s,a),u=r.yaw??0,h=Yr(u),d=$r(u);this.q.set([s,a,l,Yr(u/2),0,0,$r(u/2)]);for(let f=0;f<8;f++){let[m,g]=n[f],x=this.height(s+h*m-d*g,a+d*m+h*g);(this.extra||this.hipHeight>Je?di:fi)(f,m,g,ye+x-l,this.q,7+f*4)}this.workPositive=this.workNegative=this.absPower=this.violationTime=this.torque2Integral=this.jointViolation=0,this.jointMargin=1/0,this.buf=new t.DoubleBuffer(6);try{this.build(e)}catch(f){throw i.prototype.destroy.call(this),f}}build(t){let{M:e,m:n,d:r,q:s,v:a}=this,l={},u=this.debris||[];if(n){e.mj_forward(n,r);for(let f of this.debris)l[f.i]=[r.qpos.slice(f.b,f.b+9),r.qvel.slice(f.c,f.c+8)];for(let f=0;f<this.active.length;f++){let m=this.active[f];if(t>>m&1)continue;let g=2+3*f;e.mj_objectVelocity(n,r,e.mjtObj.mjOBJ_XBODY.value,g,this.buf,0);let[x,b,y,_,E,w]=this.buf.GetView(),S=r.xmat,A=g*9;l[m]=[[...r.xpos.slice(3*g,3*g+3),...r.xquat.slice(4*g,4*g+4),s[9+m*4],s[10+m*4]],[_,E,w,...[0,1,2].map(R=>x*S[A+R]+b*S[A+R+3]+y*S[A+R+6]),a[8+m*4],a[9+m*4]]],this.loose|=1<<m}}this.src=hx(t,this.loose,this.arm,this.world);let h=this.m=e.MjModel.from_xml_string(this.src);this.world.init?.(h);let d=this.d=new e.MjData(h);this.mask=t,this.active=an(t),this.mass=125+15.625*this.active.length,d.qpos.set(s.subarray(0,7)),d.qvel.set(a.subarray(0,6)),d.time=this.t,this.hullGeom=h.geom_bodyid.indexOf(1),this.pad=new Int16Array(h.ngeom).fill(-1),this.bgeom=this.hullGeom+2+6*this.active.length,this.endGeom=this.bgeom+6*an(this.loose).length,this.active.forEach((f,m)=>{d.qpos.set(s.subarray(7+4*f,11+4*f),7+4*m),d.qvel.set(a.subarray(6+4*f,10+4*f),6+4*m),this.pad[this.hullGeom+7+6*m]=f}),this.debris=an(this.loose).map((f,m)=>{let g=u.find(b=>b.i===f)||dx(f),x=this.active.length;return g.root=2+3*(x+m),g.b=7+4*x+9*m,g.c=6+4*x+8*m,d.qpos.set(l[f][0],g.b),d.qvel.set(l[f][1],g.c),g}),n&&(r.delete(),n.delete()),e.mj_forward(h,d),this.read()}detach(t){this.detachMask(this.mask&~(1<<t))}detachMask(t){(t&this.mask)!==this.mask&&(this.build(t&this.mask),this.u.fill(0))}updateDebris(){let t=this.d.qvel;for(let e of this.debris){if(e.settled)continue;let n=e.c,r=e.grounded&&!e.touching;for(let s=0;s<8;s++)if(ui(t[n+s])>(s<3?.06:.16)){r=!1;break}r?(e.stillSince??=this.t,this.t-e.stillSince>=.35&&(e.settled=!0)):e.stillSince=null}}collision(t,e,n,r,s=!1){let a=t-this.hullGeom-2,l={leg:a<0?-1:this.active[Math.floor(a/6)],part:a<0?"hull":fx[a%6],id:e,kind:n,reason:r,time:this.t};n==="debris"&&(this.debrisStrike??=l),n==="walker"&&(this.selfStrike??=l),!s&&(this.strike??=l,this.fault=this.strike.reason)}contact(t,e){let n=t.geom1,r=t.geom2,s=n>=this.hullGeom&&n<this.bgeom,a=s?n:r,l=s?r:n;if(a<this.hullGeom||a>=this.bgeom){if(!this.debris.length)return;let x=n>=this.bgeom?this.debris[Math.floor((n-this.bgeom)/6)]:null,b=r>=this.bgeom?this.debris[Math.floor((r-this.bgeom)/6)]:null;x&&(r<this.hullGeom||b?.settled)&&t.frame[2]<-.25&&(x.grounded=!0),b&&(n<this.hullGeom||x?.settled)&&t.frame[2]>.25&&(b.grounded=!0);return}if(l>=this.bgeom){let x=this.debris[Math.floor((l-this.bgeom)/6)];return x.touching=!0,this.collision(a,l,"debris","Debris strike",!x.settled)}if(l>=this.hullGeom)return this.collision(a,l,"walker","Leg collision");let u=l===0?"ground":this.world.surfaceKinds?.[l]||"solid",h=this.pad[a];if(h<0)return this.collision(a,l,u,"Body strike");let d=s?-t.frame[2]:t.frame[2];if(u==="ground"){if(d<.75&&ui(t.dist)<1e-12)return;this.groundMask|=1<<h,d>=.75&&(this.soleMask|=1<<h)}else{if(this.obstacleMask|=1<<h,!ux.has(u))return this.collision(a,l,u,"Unsafe footing");let[x,b,y]=this.fit[h],_=l*3,E=this.d.geom_xpos,w=this.m.geom_size,S=E[_+2]+w[_+2];if(d<.999||ui(y-ye-S)>.023)return this.collision(a,l,u,"Pad side strike");if(pr(w[_]-ui(E[_]-x),w[_+1]-ui(E[_+1]-b))<ye+.04)return this.collision(a,l,u,"Pad at edge");if(this.t===0&&!this.survey&&ui(t.dist)<1e-9)return;let A=this.survey?.patchAt(x,b,ye+.025);if(!A||A.id!==l||ui(A.z-S)>.001||!this.crossing?.allowed?.has(A))return this.collision(a,l,u,"Unverified footing")}this.contacts|=1<<h,this.M.mj_contactForce(this.m,this.d,e,this.buf);let f=this.buf.GetView(),m=t.frame,g=f[0]*m[2]+f[1]*m[5]+f[2]*m[8];this.fz[h]+=s?-g:g}read(){let{q:t,v:e,d:n,active:r}=this,s=n.qpos,a=n.qvel,l=n.geom_xpos;for(let h=0;h<7;h++)t[h]=s[h];for(let h=0;h<6;h++)e[h]=a[h];let u=1/0;for(let h=0;h<r.length;h++){let d=r[h],f=3*(this.hullGeom+7+6*h),m=this.fit[d];m[0]=l[f],m[1]=l[f+1],m[2]=l[f+2];for(let g=0;g<4;g++)t[7+4*d+g]=s[7+4*h+g],e[6+4*d+g]=a[6+4*h+g];u=pr(u,Co(t,7+4*d))}this.jointMargin=u,this.jointViolation=wo(this.jointViolation,-u),this.contacts=this.obstacleMask=this.groundMask=this.soleMask=0,this.fz.fill(0),this.strike=this.debrisStrike=this.selfStrike=null;for(let h of this.debris)h.grounded=h.touching=!1;if(n.ncon){let h=n.contact;try{for(let f=0;f<n.ncon;f++){let m=h.get(f);try{this.contact(m,f)}finally{m.delete()}}}finally{h.delete()}let d=this.groundMask&~this.soleMask;for(let f=0;f<r.length;f++){let m=r[f];d>>m&1?(this.collision(this.hullGeom+7+6*f,0,"ground","Pad side strike"),this.contacts&=~(1<<m),this.fz[m]=0):this.fz[m]=wo(0,this.fz[m])}}if(this.debris.length){this.updateDebris();let h=n.xpos,d=n.xquat;for(let f of this.debris)for(let m=0;m<3;m++){let g=f.root+m,x=f.links[m];for(let b=0;b<3;b++)x.pos[b]=h[3*g+b];for(let b=0;b<4;b++)x.quat[b]=d[4*g+b]}}}physics(){let{M:t,m:e,d:n,q:r,active:s}=this;t.mj_step(e,n),t.mj_rnePostConstraint(e,n);let a=n.qpos,l=n.actuator_force,u=0,h=0,d=0;for(let m=0;m<s.length;m++)for(let g=0;g<4;g++){let x=s[m],b=l[4*m+g],y=b*(a[7+4*m+g]-r[7+4*x+g]);y>0?u+=y:h-=y,d+=b*b}if(this.absPower=(u+h)/ie,this.workPositive+=u,this.workNegative+=h,this.torque2Integral+=d*ie,this.t+=ie,this.read(),this.jointMargin<0&&(this.violationTime+=ie),this.crossing||this.stride){let m=0,g=0;for(let x of s)this.fz[x]>40&&(g+=this.fit[x][2]-ye,m++);m>=2&&(this.supportDatum=g/m)}else this.supportDatum=void 0;let f=r[2]-(this.supportDatum??this.height(r[0],r[1]));ui(n.time-this.t)>1e-6||!Number.isFinite(f)?this.fault="Solver reset":this.strike?this.fault=this.strike.reason:f<Math.max(.64,this.hipHeight+this.extra-1.25)||f>this.hipHeight+this.extra+1.25?this.fault="Height limit":r[4]**2+r[5]**2>.0669872981&&(this.fault="Tilt limit")}destroy(){this.d?.delete(),this.m?.delete(),this.buf?.delete(),this.d=this.m=this.buf=null}};function di(i,t,e,n,r,s=0){let a=ye-n;if(a<=3.14)return fi(i,t,e,n,r,s);let l=t*To[i]+e*Ao[i]-Li,u=e*To[i]-t*Ao[i],h=Wh(l*l+u*u);fi(i,t,e,n,r,s);let d=te((a-3.14)/1.15,0,1),f=d*d*(3-2*d),m=r[s+1],g=m+f*(wo(-.515,-.49+.53*(4.77-a))-m),x=h-Fn*Yr(g),b=n-Fn*$r(g),y=(x*x+b*b-Dn*Dn-pn*pn)/(2*Dn*pn),_=-Vd(te(y,-.998,.998)),E=Ss(b,x)-Ss(pn*$r(_),Dn+pn*Yr(_));return r[s+1]=g,r[s+2]=E-g,r[s+3]=_,pr(1-ui(y),.95-ui(r[s]))}var Gd={pairs:.95,ripple:.9,wave:.45,crawl:.4},jr=i=>Object.hasOwn(Gd,i),Ui=i=>i==="climb"||i==="precise",Ms=i=>jr(i)?Gd[i]:i==="climb"?.7:i==="precise"?.35:i==="strider"?1.5:1/0,nc=(i,t=1/i.length)=>{let e=Array(8).fill(0);return i.forEach((n,r)=>e[n]=t*r),e},$E={climb:"Step over",precise:"Careful climb",pairs:"Classic pairs",ripple:"Classic ripple",wave:"Classic wave",crawl:"Classic crawl",stride:"Long stride",run:"Run",gallop:"Gallop",trot:"Diagonal trot",strider:"Tripod stride",bound:"Short bound"},Wd=(i,t,e)=>i==="bound"&&(t>=6||t>=4&&e.hipHeight>3.5)&&e.assist&&!e.reference;function $h(i,t,e,n,r={}){if(r.hipHeight>3.5&&t>=4&&!jr(i)&&!Ui(i))return i==="gallop"?[1.2,.48,.145,.025,1,.355]:i==="run"||i==="bound"?[1.11,.47,.135,.03,2,.135]:[1.32,.55,.155,.018,2,.14];let s=te(4.22/Math.max(.2,e),.78,1);if(Wd(i,t,r))return[.85,.46,.14,.025,2,.23];if(i==="run"&&t===4&&r.assist&&!r.reference&&n&&(n&15)===n>>4)return[1,.47,.15,.025/.65,2,.135];if(r.assist&&r.hipHeight===Qn&&i==="run"&&t>=6)return[.9108*s,.405,t===7?.32:.14,t===7?.06:.03,2,.135];if(r.assist&&r.hipHeight===Qn&&i==="gallop"&&(n===189||t===8))return[.846*s,.4,.14,.03,1,.355];if(t<=5&&(i==="pairs"||i==="ripple"))return[1.72,.807,.105,0,1,.3];switch(i){case"climb":if(t===8)return[2.6,.54,.18,0,1,.3];case"precise":return[5,.77,.18,0,1,.3];case"pairs":return[1.86,.753,.115,0,1,.3];case"ripple":return[1.86,.764,.105,0,1,.3];case"wave":return[3.52,.876,.082,0,1,.3];case"crawl":return[3.68,.89,.07,0,1,.3];case"strider":return[1.5,.69,.11,0,3,.17];case"swing":return[1.26,.69,.19,.05,3,.19];case"stride":return[1.24,.47,.115,.02/(t<=4?.65:1),2,.14];case"trot":return[1.02,.485,.11,.02/(t<=4?.65:1),2,.135];case"gallop":return[.846*s,.4,.32,.145,1,.355];case"bound":return[.5432,.46,.12,.114,2,.135];default:return[.9108*s,.405,.32,.114,2,.135]}}function px(i,t){return(i?[0,.5,0,.5,0,.5,0,.5]:[0,.5,.25,.75,0,.5,.25,.75]).map(n=>(1+n+.012-t)%1)}function Xd(i,t,e,n,r={}){let s=an(i),a=s.length,l=t.travel,[u,h,d,f,m,g]=$h(e,a,n,i,r);a<=4?f*=.65:a===5&&(f*=.85),u=r.T??u,d=r.lift??d,f=r.amp??f,h=r.duty??h;let x=[],b=(y,_,E=0,w=1,S=0)=>x.push({name:y,phase:_,duty:te(h+E,.29,.94),T:u*w,lift:d,amp:f,freq:m,mid:g,penalty:S});if(a<3)return[{name:"Hold",phase:Array(8).fill(0),duty:1,T:.64,lift:0,amp:0,freq:1,mid:0,penalty:0}];if(Ui(e)){let y=e==="climb"&&a===8;b(y?"High step \xB7 fours":"High step \xB7 pairs",px(y,h))}else if(e==="pairs"&&a>5)b("Opposite pairs",[0,.5,.25,.75,0,.5,.25,.75]);else if(e==="wave")b("Single wave",nc(s));else if(e==="ripple"||e==="crawl"||e==="pairs"){let y=Math.ceil(a/2),_=[];for(let E=0;E<y;E++)_.push(s[E]),E+y<a&&_.push(s[E+y]);b(e==="crawl"?"Crawl and settle":e==="pairs"?"Split pairs":"Staggered ripple",nc(_))}else if(e==="strider"&&a===3){let y=s.findIndex(E=>i>>(E+3)%8&1&&i>>(E+5)%8&1),_=(Math.max(0,y)+2)%3;b("Rolling tripod",nc(s.slice(_).concat(s.slice(0,_))))}else if(Wd(e,a,r)){let y=s.filter(E=>l[E][0]>Math.abs(l[E][1])),_=a===6&&y.length===2?y:s.filter(E=>l[E][0]>=0);b("Fore\u2013aft bound",l.map((E,w)=>_.includes(w)?.5:0))}else if(e==="bound")b("Synchronous",Array(8).fill(0));else if(e==="gallop"){let y=s.slice().sort((w,S)=>l[w][0]-l[S][0]),_=r.assist&&r.hipHeight===Qn&&i===189,E=y.slice(_?-2:Math.floor(a/2));for(let w of[!1,!0])for(let S of[!0,!1]){let A=Array(8).fill(0);for(let N of s){let I=E.includes(N),P=l[N][1]>0===(I||!w?S:!S);A[N]=I?P?.445:.315:P?.14:0}let R=Math.min(...s.map(N=>A[N]));for(let N of s)A[N]-=R;b((w?"Rotary":"Transverse")+(S?" L":" R"),A,0,1,w?.025:0)}}else if(e==="swing"||a===3){for(let[y,_]of[s,[s[0],...s.slice(1).reverse()]].entries())b(y?"Reverse arc":"Forward arc",nc(_),0,1,.02*y);e!=="swing"&&b("Synchronous",Array(8).fill(0),0,1,.05)}else{let y=[];for(let E=1;E<i;E++){if((i&E)!==E||!(E>>s[0]&1)||Math.abs(a-2*an(E).length)>1)continue;let w=0;for(let S of[E,i^E]){let A=0,R=0,N=an(S);for(let I of N)A+=l[I][0],R+=l[I][1];w+=(A*A+R*R)/N.length**2}y.push({m:E,cost:w})}let _=y.sort((E,w)=>E.cost-w.cost);for(let E=0;E<Math.min(2,_.length);E++){let w=Array.from({length:8},(S,A)=>_[E].m>>A&1?0:.5);E===1&&_[E].cost>_[0].cost+1.4||(b(a===4?"Diagonal A\u2013B":e==="stride"?"Long exchange":"Alternating",w,0,1,E*.025),a===4&&b("Diagonal B\u2013A",w.map(S=>.5-S),0,1,.005),e!=="trot"&&b("Extended stance",w,.055,.96,.025))}}return x}var{cos:Ki,sin:Qi,min:cn,max:ln,abs:mr,hypot:jh,atan2:mx,ceil:qd,PI:gx}=Math,_x=i=>mx(Qi(i),Ki(i)),pi=(i,t,e)=>i+(t-i)*e,vx=i=>i*i*i*(10+i*(-15+6*i)),Yh=["upper link","middle link","shin","pad"],$d=[.069,.055,.025,ye],yx=(i,t)=>jh(t[0]-i[0],t[1]-i[1]);function ic(i,t,e,n,r=n){let s=0,a=1;for(let l=0;l<3;l++){let u=l===2?r:n,h=e.lo[l]-u,d=e.hi[l]+u,f=i[l],m=t[l]-f;if(mr(m)<1e-9){if(f<h||f>d)return!1;continue}let g=(h-f)/m,x=(d-f)/m;if(s=ln(s,cn(g,x)),a=cn(a,ln(g,x)),s>a)return!1}return!0}function Zh(i,t,e,n,r){let s=Ke[i]+e,a=s+n[0],l=Ki(a),u=Qi(a),h=[t[0]+Li*Ki(s),t[1]+Li*Qi(s),t[2]],d=(g,x,b)=>[g[0]+x*Ki(b)*l,g[1]+x*Ki(b)*u,g[2]+x*Qi(b)],f=d(h,Fn,n[1]),m=d(f,Dn,n[1]+n[2]);return[h,f,m,d(m,pn-.06,n[1]+n[2]+n[3]),r]}var Yd=(i,t)=>({id:i.id,kind:i.kind,lo:[i.x0,i.y0,i.z0-.18],hi:[i.x1,i.y1,t?.z??i.z1+.14],top:t}),jd=class{constructor(t){this.map=t,this.boxes=[],this.issue=null,this.avoided=0}scan(t){let e=this.map;this.boxes=[],this.issue=null;let n=new Map(e.patches.map(r=>[r.id,r]));for(let r of e.volumes.values()){if(r.x1<t.q[0]-27||r.x0>t.q[0]+27||r.y1<t.q[1]-27||r.y0>t.q[1]+27)continue;let s=Yd(r,n.get(r.id));s.top&&(s.lo[2]=cn(s.lo[2],e.height(r.x0,r.y0)-.1)),this.boxes.push(s)}this.loose=[],this.fallen=[];for(let r of e.scatter.values()){let s=Yd(r);s.hi[2]=r.z1+.035,this.fallen.push(s),r.settled&&(this.loose.push(s),s.hi[2]>e.height(r.x0,r.y0)+.48&&this.boxes.push(s))}this.crossing=t.crossing}region(t,e=5.5){let n=t[0],r=t[1];return this.boxes.filter(s=>s.lo[0]<n+e&&s.hi[0]>n-e&&s.lo[1]<r+e&&s.hi[1]>r-e)}hit(t,e,n,r=null){let s=e[4];for(let a of n){let[l,u,h]=a.lo,[d,f,m]=a.hi,g=a.id<0,x=g?.037:a.top?.055:.135,b=a.top&&this.crossing?.allowed.has(a.top);for(let y=0;y<4;y++){let _=e[y===3?4:y],E=e[y+1],w=$d[y]+x;if(cn(_[0],E[0])>d+w||ln(_[0],E[0])<l-w||cn(_[1],E[1])>f+w||ln(_[1],E[1])<u-w||cn(_[2],E[2])>m+w||ln(_[2],E[2])<h-w)continue;let S=b&&y>=2?y===3?ye+.018:.043:w;if(ic(_,E,a,w,S)&&!(y===3&&b&&s[2]>=m+ye-.012&&this.map.patchAt(s[0],s[1],.095)===a.top))return{leg:t,part:Yh[y],box:a}}if(r)for(let y=0;y<3;y++){let _=r[y],E=r[y+1],w=e[y],S=e[y+1],A=$d[y]+.04;if(cn(_[0],E[0],w[0],S[0])>d+A||ln(_[0],E[0],w[0],S[0])<l-A||cn(_[1],E[1],w[1],S[1])>f+A||ln(_[1],E[1],w[1],S[1])<u-A||cn(_[2],E[2],w[2],S[2])>m+A||ln(_[2],E[2],w[2],S[2])<h-A)continue;let R=ln(mr(_[0]-w[0]),mr(_[1]-w[1]),mr(_[2]-w[2]),mr(E[0]-S[0]),mr(E[1]-S[1]),mr(E[2]-S[2])),N=qd(R/.08);for(let I=1;I<N;I++){let P=I/N,C=[pi(_[0],w[0],P),pi(_[1],w[1],P),pi(_[2],w[2],P)],z=[pi(E[0],S[0],P),pi(E[1],S[1],P),pi(E[2],S[2],P)];if(ic(C,z,a,A))return{leg:t,part:Yh[y],box:a}}}if(r)for(let y=0;y<5;y++){let _=r[y],E=e[y],w=[.07,.07,.054,.026,ye][y];if(!(cn(_[2],E[2])>m+w+.026||!ic(_,E,a,w+.03,w+.012))&&!(y===4&&b&&cn(_[2],E[2])>=m+ye-.012&&this.map.patchAt(_[0],_[1],.095)===a.top&&this.map.patchAt(E[0],E[1],.095)===a.top))return{leg:t,part:Yh[cn(y,3)],box:a}}}return null}flight(t,e,n){let r=this.region(t.q),s=this.loose||[];if(this.fallen.length){let h=t.q[0]-t.X,d=t.q[1]-t.Y,f=n.from[0]+h,m=n.from[1]+d,g=n.end[0]-n.from[0],x=n.end[1]-n.from[1];for(let b of this.fallen){let y=.5*(b.lo[0]+b.hi[0])-f,_=.5*(b.lo[1]+b.hi[1])-m,E=te((g*y+x*_)/ln(1e-4,g*g+x*x),0,1);if((y-E*g)**2+(_-E*x)**2<.34**2&&b.hi[2]<ln(n.from[2],n.end[2])+.5){n.lift=ln(n.lift,.23);break}}}if(!s.length)return this.testFlight(t,e,n,r);let a=r.concat(s),l=this.testFlight(t,e,n,a);if(!l||l.box.id>0)return l;let u=n.lift;for(let h of[u+.12,u+.24])if(n.lift=h,l=this.testFlight(t,e,n,a),!l)return null;return n.lift=u,l}testFlight(t,e,n,r){if(!r.length)return null;let s=null,a=t.q[0]-t.X,l=t.q[1]-t.Y;for(let u=0;u<=20;u++){let h=u/20,d=n.dur*h,f=Zd(n,h);f[0]+=a,f[1]+=l;let m=[t.q[0]+d*t.vx,t.q[1]+d*t.vy,t.zbase],g=Jd(e,f,m,t.ang+d*t.rotSpeed,t.stride||t.hipHeight>Je),x=this.hit(e,g,r,s);if(x)return x;s=g}return null}predict(t,e,n,r){if(!this.boxes.length||e.length<2||!t.p||!t.active.length)return null;let s=t.p,a=s.T*(1-s.duty),l=cn(t.cap,r),[u,h]=t.q;if(l<.01&&jh(t.vx,t.vy)<.1&&mr(t.rotSpeed)<.01)return null;let d=ln(.18,l,jh(t.vx,t.vy)),f=cn(15,ln(4.6,d*d/2.9+2.9)),m=cn(5.5,ln(1.4,f/d)),g=this.region(t.q,f+5.7);if(!g.length)return null;let x=S=>t.ang+te(_x((t.aimYaw??t.heading)-t.ang),-.39*S,.39*S),b=S=>{let A=l*S,R=cn(.26,S)*ln(0,1-S*.55);for(let N=1;N<e.length;N++){let I=e[N-1],P=e[N],C=yx(I,P);if(A<=C&&C>1e-6)return[pi(I[0],P[0],A/C)+R*(t.vx-l*Ki(n)),pi(I[1],P[1],A/C)+R*(t.vy-l*Qi(n))];A-=C}return e.at(-1).slice()},y=[],_=[],E=[u-t.X,h-t.Y];for(let S of t.active){let A=t.air[S],R=(s.phase[S]+s.duty-t.phase+1)%1*s.T;R>s.T-.0021&&!A&&(R=0);let N=I=>[I[0]+E[0],I[1]+E[1],I[2]];A&&(A={...A,start:A.start-t.t,from:N(A.from),end:N(A.end)},R<A.start+A.dur&&(R+=s.T)),y[S]={foot:t.fit[S].slice(),lift:R,a:A}}let w=qd(m/cn(.085,ln(.023,a/8)));for(let S=0;S<=w;S++){let A=m*S/w,R=b(A),N=x(A);R[2]=S===0?t.q[2]:(t.hipHeight??Je)+(t.extra||0)+this.map.height(R[0],R[1]);let I=g.filter(P=>P.lo[0]<R[0]+5.5&&P.hi[0]>R[0]-5.5&&P.lo[1]<R[1]+5.5&&P.hi[1]>R[1]-5.5);for(let P of I)if(ic(R,R,P,.5,.43))return{leg:-1,part:"hull",box:P,body:R,t:A};for(let P of t.active){let C=y[P];if(C.a&&A>=C.a.start+C.a.dur&&(C.foot=C.a.end,C.a=null),!C.a&&A>=C.lift){let B=C.lift+a+.5*s.T*s.duty,q=x(B),W=t.pose.body[P],$=b(B),G=$[0]+W[0]*Ki(q)-W[1]*Qi(q),j=$[1]+W[1]*Ki(q)+W[0]*Qi(q);C.a={from:C.foot,end:[G,j,this.map.height(G,j)+ye],start:C.lift,dur:a,tripod:!!t.stride,lift:s.lift},C.lift+=s.T}if(!I.length){_[P]=null;continue}let z=C.a?Zd(C.a,te((A-C.a.start)/C.a.dur,0,1)):C.foot,L=Jd(P,z,R,N,t.stride||t.hipHeight>Je),X=this.hit(P,L,I,_[P]);if(X)return{...X,body:R,t:A};_[P]=L}}return null}};function Zd(i,t){let e=vx(t);return[pi(i.from[0],i.end[0],e),pi(i.from[1],i.end[1],e),pi(i.from[2],i.end[2],e)+i.lift*(i.tripod?64*(t*(1-t))**3:Qi(gx*t)**2)]}function Jd(i,t,e,n,r){let s=t[0]-e[0],a=t[1]-e[1],l=Ki(n),u=Qi(n),h=[];return(r?di:fi)(i,s*l+a*u,a*l-s*u,t[2]-e[2],h),Zh(i,e,n,h,t)}var{sin:ei,cos:Bn,min:tr,max:Ni,abs:Ro,ceil:QE,hypot:tp,floor:Es,atan2:sc}=Math,ws=(i,t)=>tp(t[0]-i[0],t[1]-i[1]),Jh=i=>(i=te(i,0,1),i*i*i*(10+i*(-15+6*i))),xx=i=>sc(ei(i),Bn(i)),rc=1.53,ep=[[0,0]];for(let i of[.15,.29,.44,.62,.82,1.02])for(let t=0;t<12;t++)ep.push([i*Bn(t*Math.PI/6),i*ei(t*Math.PI/6)]);function Po(i,t,e){let{from:n,end:r,peak:s}=i,a=s-n[2],l=s-r[2],u=a>.36,h=l>.36,d=Jh((t-(u?.26:.04))/(1-(u?.26:.04)-(h?.26:.04)));return e[0]=n[0]+d*(r[0]-n[0]),e[1]=n[1]+d*(r[1]-n[1]),e[2]=s-a*(1-Jh(t/(u?.49:.51)))-l*Jh((t-(h?.51:.49))/(h?.49:.51)),e}var Kd=(i,t,e)=>Es((t-i.origin)/i.cell)+i.size*Es((e-(i.originY??i.origin))/i.cell);function bx(i,t){return tp(Ni(0,i.x0-t.x1,t.x0-i.x1),Ni(0,i.y0-t.y1,t.y0-i.y1))<.7}var Qd=class{constructor(t){this.map=t,this.passable=new Uint8Array(t.size**2),this.preview=[],this.next=[],this.reason="",this.status="Surveying"}surfaces(t,e){this.clearance=t.clearance;let n=this.map,r=n.size,s=n.cell,{origin:a,originY:l=a}=n,u=n.patches.filter(m=>tr(m.x1-m.x0,m.y1-m.y0)>.44),h=new Set;for(let m of u){let g=n.height((m.x0+m.x1)*.5,(m.y0+m.y1)*.5);(t.tick===0&&t.active.filter(b=>{let y=t.fit[b];return Ro(y[2]-ye-m.z)<.01&&n.patchAt(y[0],y[1],.12)===m}).length>=3||Ro(m.z-g)<=rc||t.active.some(b=>t.fz[b]>40&&n.patchAt(...t.fit[b].slice(0,2),.04)===m))&&h.add(m)}let d=!0;for(;d;){d=!1;for(let m of u)if(!h.has(m)){for(let g of h)if(Ro(m.z-g.z)<=rc&&bx(m,g)){h.add(m),d=!0;break}}}this.allowed=h,this.nearby=u.filter(m=>m.x1>t.q[0]-25&&m.x0<t.q[0]+25&&m.y1>t.q[1]-25&&m.y0<t.q[1]+25);let f=e.passable=this.passable;f.fill(0);for(let m of h){let g=Ni(0,Es((m.x0-a-.51)/s)),x=tr(r-1,Es((m.x1-a+.51)/s));for(let b=Ni(0,Es((m.y0-l-.51)/s)),y=tr(r-1,Es((m.y1-l+.51)/s));b<=y;b++)for(let _=g+b*r;_<=x+b*r;_++)n.rigid[_]&&n.top[_]<=m.z+.02&&!n.transient[_]&&(f[_]=1)}}check(t,e,n,r,s=null){let a=e[0]-n[0],l=e[1]-n[1],u=Bn(r),h=ei(r),d=[];if(fi(t,u*a+h*l,u*l-h*a,e[2]-n[2],d)<.045||Co(d)<.07)return!1;if(this.clearance){let y=Zh(t,n,r,d,e.slice()),_=this.clearance.hit(t,y,this.local,s?.prev);if(s&&(s.prev=y),_)return this.lastHit=_,!1}let f=Ke[t]+r+d[0],m=d[1]+d[2]+d[3],g=-ei(m)*pn,x=-Bn(m)*pn*Bn(f),b=-Bn(m)*pn*ei(f);for(let y of this.nearby){if(y.z<e[2]-.024)continue;let _=te((y.z+.04-e[2])/g,0,1);for(let E=0;E<=4;E++){let w=e[0]+x*_*E*.25,S=e[1]+b*_*E*.25;if(w>=y.x0-.055&&w<=y.x1+.055&&S>=y.y0-.055&&S<=y.y1+.055)return!1}}return!0}choose(t,e,n,r,s,a,l,u){let h=this.map,d=[],f=[],m=null,g=1/0;for(let[x,b]of ep){let y=x*x+b*b;if(y>g+.02)break;let _=n[0]+x,E=n[1]+b,w=Kd(h,_,E),S=h.patchAt(_,E,.155),A;if(S&&this.allowed.has(S))A=S.z;else if(h.terrain[w]&&!h.blocked(_,E,.165))A=h.height(_,E);else continue;let R=[_,E,A+ye];if(Ro(R[2]-e[2])>rc||ws(e,R)>2.98||!this.check(t,R,a,l+u)||!this.check(t,R,s,l+u))continue;let N=Ni(e[2],R[2])+.165;for(let L=1;L<14;L++){let X=L/14,B=e[0]+X*(_-e[0]),q=e[1]+X*(E-e[1]),W=Kd(h,B,q);if(h.occupied[W]&&!this.passable[W]){N=1/0;break}h.terrain[W]&&(N=Ni(N,h.z[W]+ye+.115)),h.occupied[W]&&(N=Ni(N,h.top[W]+ye+.135))}if(N-tr(R[2],e[2])>rc+.2)continue;let I={from:e,end:R,peak:N},P=!0,C={};for(let L=0;L<=16;L++){let X=L/16;Po(I,X,f);for(let B=0;B<3;B++)d[B]=r[B]+(s[B]-r[B])*X;if(!this.check(t,f,d,l+X*u,C)){P=!1;break}}if(!P)continue;let z=y+.008*Ro(A+ye-e[2])+.04*Ni(0,ws(e,R)-1.95)**2;z<g&&(m={i:t,from:e,to:R,peak:N,raised:!!S,kind:S?.kind,id:S?.id},g=z)}return m}forecast(t,e,n){let{p:r,active:s,phase:a}=t,l=r.T,u=l*(1-r.duty);this.preview=[],this.next=[],this.reason="",this.distance=0;let h=t.mode==="climb"&&t.mask===255,d=tr(n,h?.7:.35);if(this.status="Flat approach",this.speed=d,s.length<6){this.status=this.reason="Need 6 legs",this.speed=0;return}if(e.length<2||d<.01){this.speed=0,this.status="Holding";return}let f=[],m=t.q[0]-t.X,g=t.q[1]-t.Y,x=t.dest.map((w,S)=>{let A=t.air[S]?.end||w;return[A[0]+m,A[1]+g,A[2]]}),b=w=>t.ang+te(xx(t.heading-t.ang),-.22*w,.22*w),y=w=>{let S=d*w;for(let A=1;A<e.length;A++){let R=e[A-1],N=e[A],I=ws(R,N);if(I>=S&&I>1e-6)return[R[0]+S*(N[0]-R[0])/I,R[1]+S*(N[1]-R[1])/I];S-=I}return[...e.at(-1)]};for(let w of s){let S=(r.phase[w]+r.duty-a+1)%1*l;S>l-.0021&&!t.air[w]&&(S=0),t.air[w]&&S<t.air[w].start+t.air[w].dur-t.t&&(S+=l);for(let A=0;A<9&&A*l*d<13;A++)f.push([S+A*l,w])}f.sort((w,S)=>w[0]-S[0]);let _=()=>s.reduce((w,S)=>w+x[S][2]-ye,0)/s.length;for(let w=0;w<f.length;){let S=f[w][0],A=[],R=S+u,N=R+.5*l*r.duty,I=y(S),P=y(R),C=y(S+l),z=y(N),L=b(N),X=(t.hipHeight??Je)+_();this.local=this.clearance?.region(P,7),I.push(X),P.push(X),C.push(X);let B=!0;for(let[W,$]of[I,y(S+u/2),P])for(let G of this.nearby)W>=G.x0-.46&&W<=G.x1+.46&&$>=G.y0-.46&&$<=G.y1+.46&&G.z>X-.52&&(B=!1);let q=new Set;do{let W=f[w++][1],$=t.pose.body[W],G=[z[0]+Bn(L)*$[0]-ei(L)*$[1],z[1]+ei(L)*$[0]+Bn(L)*$[1]],j=this.choose(W,x[W],G,I,P,C,b(S),b(R)-b(S));j?A.push(j):B=!1,q.add(W)}while(w<f.length&&f[w][0]-S<1e-4);if(B){let W=[],$=A.map(nt=>({from:nt.from,end:nt.to,peak:nt.peak}));for(let nt=0;nt<=8&&B;nt++)for(let _t=0;_t<A.length;_t++){let Ft=W[_t]=Po($[_t],nt/8,W[_t]||[]);for(let Ht=0;Ht<_t;Ht++)ws(W[Ht],Ft)<.29&&(B=!1);for(let Ht of s)!q.has(Ht)&&ws(x[Ht],Ft)<.29&&(B=!1)}let G=[];for(let nt of s)if(!q.has(nt)){let _t=x[nt];this.check(nt,_t,P,b(R))||(B=!1);for(let Ft of[.25,.5,.75]){let Ht=y(S+Ft*u);Ht.push(X),this.check(nt,_t,Ht,b(S+Ft*u))||(B=!1)}G.push(sc(_t[1]-P[1],_t[0]-P[0]))}G.sort((nt,_t)=>nt-_t),Ni(...G.map((nt,_t)=>(G[_t+1]??G[0]+2*Math.PI)-nt))>Math.PI-.03&&(B=!1)}if(!B){this.distance=S*d,this.speed=tr(d,Math.sqrt(1.8*Ni(0,this.distance-.11))),this.reason=this.speed<.01?"No safe step":"Checking ahead";break}for(let W of A)x[W.i]=W.to,W.time=S,this.next[W.i]??=W,W.path=Array.from({length:17},($,G)=>Po({from:W.from,end:W.to,peak:W.peak},G/16,[])),this.preview.push(W);this.distance=R*d}let E=this.preview.slice(0,8);E.some(w=>w.to[2]>w.from[2]+.24)?this.status="Stepping up":E.some(w=>w.to[2]<w.from[2]-.24)?this.status="Stepping down":E.some(w=>w.raised)&&(this.status="On top"),!this.speed&&this.reason&&(this.status=this.reason)}plan(t,e,n,r,s,a){let[l,u]=t.q,h=s,d=r?a.speed:n,f=r?e.route:[[l,u],[l+21*Bn(h),u+21*ei(h)]];if(this.forecast(t,f,d),this.rerouted=!1,!this.reason||this.distance>3.15||f.length<2||d<.05||t.active.length<6)return;let m=w=>({preview:this.preview,next:this.next,status:this.status,speed:this.speed,reason:this.reason,distance:this.distance,route:w}),g=m(f),x=sc(f[1][1]-u,f[1][0]-l),b=ws(f[0],f[1]),y=tr(d,t.mode==="climb"&&t.mask===255?.7:.35);for(let w of r?[0,.85,-.85,1.7,-1.7]:[0]){let S=f;if(w){if(b<4.7)continue;let A=tr(b*.48,3.8),R=[l+A*Bn(x)-w*ei(x),u+A*ei(x)+w*Bn(x)],N=tr(b,A+3),I=[l+N*Bn(x)-w*ei(x),u+N*ei(x)+w*Bn(x)];if(!e.segment(f[0],R,3.36)||!e.segment(R,I,3.36)||!e.segment(I,f[1],3.36))continue;S=[f[0],R,I,...f.slice(1)]}if(this.forecast(t,S,w?y:y*.69),(this.distance>g.distance+.24||!this.reason&&g.reason)&&(g=m(S)),!g.reason||g.distance>6)break}let{route:_,...E}=g;Object.assign(this,E),_!==f&&(e.route=_,e.status="Foot detour",this.rerouted=!0,e.angle=a.angle=sc(_[1][1]-u,_[1][0]-l)),this.reason&&this.distance<.4&&(this.speed=0),this.speed||(this.status="No safe step")}anchor(t,e){let n=this.next[e];if(!n)return null;let r=[n.to[0]+t.X-t.q[0],n.to[1]+t.Y-t.q[1],n.to[2]];return r.peak=n.peak,r}};var{sin:ki,cos:Wn,sqrt:Rs,acos:Sx,asin:np,atan2:Oi,min:Vn,max:mn,abs:qe,PI:Zr}=Math,mi=.32,Do=2.04,Ts=1.71,ip=2.53,Jr=.052,Kh=2*Zr,ac=.95,zn=Array.from({length:8},(i,t)=>(t+.5)*Zr/4),Hn=zn.map(Wn),Gn=zn.map(ki),Mx=i=>[0,1,2,3,4,5,6,7].filter(t=>i>>t&1),As=(i,t,e)=>Vn(e,mn(t,i)),Bi=(i,t)=>Rs(i*i+t*t),Cs=i=>i-Kh*Math.floor(i/Kh+.5),wx=i=>i*i*i*(10+i*(-15+6*i)),ni=([i,t],e)=>[Wn(e)*i-ki(e)*t,ki(e)*i+Wn(e)*t],Qh=(i,t)=>[i*Wn(t),i*ki(t)],rp=(i,t)=>i*i+t*t,oc=()=>new Float64Array(8),Ex=(i,t)=>{if(!Number.isInteger(i)||i<0||i>255)throw Error("Attachment mask outside 0 through 255");let e=Mx(i),n=e.length,r=t.course??0,s=t.yaw??r,a=t.duty??(t.mode==="gallop"?.4:.44),l=t.period??(t.mode==="gallop"?.846:.88),u=t.speed??2.4,h=t.stride??qe(u)*l*a,d=t.height??3.1,f=t.heave??.12,m=t.lift??.18,g=t.reserve??.055;if(!Number.isFinite(r+s+h+a+d+f+m+g)||f<0||h<0||d<=0||a<=0||a>1||m<0||g<0||g>.45)throw Error("Invalid stance envelope");let x=(1-Rs(1-4*Rs((1-a)/30)))/2,b=.5+((1-a)*x-wx(x))/a;return{active:e,n,mask:i,course:r,yaw:s,stride:h,duty:a,ext:b,height:d,heave:f,lift:m,reserve:g,range:Tx(d,m,f,g)}};function Fo(i,t){if(Jr-t>3.5){let f=[],m=di(0,(i+mi)*Hn[0],(i+mi)*Gn[0],t,f);return{p:f[1],k:f[2],a:f[3],gap:Vn(m,Co(f))}}let e=As(.07+.52*(i-2.85),-.64,1.1),n=-Rs(ip*ip-e*e),r=i-e,s=t-n,a=(r*r+s*s-Do*Do-Ts*Ts)/(2*Do*Ts),l=-Sx(As(a,-1,1)),u=Oi(s,r)-Oi(Ts*ki(l),Do+Ts*Wn(l)),h=Oi(n,e)-u-l,d=Vn(u+.6,2.05-u,l+2.95,-.11-l,h+2.8,.75-h);return qe(a)>1&&(d=Vn(d,1-qe(a))),{p:u,k:l,a:h,gap:d}}var Io=new Map;function Tx(i,t,e,n){let r=[i,t,e,n].join("/");if(Io.has(r))return Io.get(r);let s=u=>{for(let h=0;h<9;h++)if(Fo(u,Jr-i-e+(t+2*e)*h/8).gap<n+1e-4)return!1;return!0},a=u=>{let h=2.65,d=u;for(let f=0;f<17;f++){let m=.5*(h+d);s(m)?h=m:d=m}return h},l=s(2.65)?[a(.92),a(5.89)]:[1/0,-1/0];return Io.size>40&&Io.clear(),Io.set(r,l),l}function Ax(i,t){let e=Do*Wn(t.p),n=Ts*Wn(t.p+t.k),r=Wn(t.p+t.k+t.a);return((1.75+3.25)*e+3*(e+.5*n)+2.5*(e+n)+2.5*(e+n+1.235*r)+.875*i)/15.625}function sp(i,t,e){let n=0,r=0;for(let s of i){let a=t[s][0]-mi*Hn[s],l=t[s][1]-mi*Gn[s],u=Bi(a,l),h=Ax(u,Fo(u,e))/u;n+=mi*Hn[s]+h*a,r+=mi*Gn[s]+h*l}return[n/(8+i.length),r/(8+i.length)]}function Cx(i){let{active:t,n:e,height:n}=i,r=[],s=Kh/e,a=t.reduce((f,m,g)=>f+zn[m]-g*s,0)/e,l=t.map((f,m)=>a+m*s),u=t.map((f,m)=>e===4?.5*(zn[f]+zn[t[(m+2)%4]]+(m>=2?Zr:-Zr)):zn[f]);function h(f,m,g,x){let b=t.map((A,R)=>zn[A]+g*((1-x)*u[R]+x*l[R]-zn[A])),y=zn.map(A=>Qh(3.17,A)),_=oc(),E=oc(),w=0,S=0;for(let A=0;A<4;A++){for(let R=0;R<e;R++){let N=t[R];y[N]=[m*Wn(b[R])+w,m*ki(b[R])+S]}if(g===0)break;[w,S]=sp(t,y,Jr-n)}for(let A of t){let[R,N]=y[A],I=R*Hn[A]+N*Gn[A]-mi,P=N*Hn[A]-R*Gn[A];_[A]=Bi(I,P),E[A]=Oi(P,I)}r.push({name:f,radii:_,angle:E})}if(i.supplied){let f=oc(),m=oc();for(let g of t){let[x,b]=i.supplied[g],y=x*Hn[g]+b*Gn[g]-mi,_=b*Hn[g]-x*Gn[g];f[g]=Bi(y,_),m[g]=Oi(_,y)}return[{name:"current",radii:f,angle:m}]}let d=n>3.5?2.55:3.17-.04*(8-e);return h("radial",d,0,0),e>=3&&e<8&&(h("spread",d,1,1),h("balanced",d,.68,1),h("moderate",d,.4,1)),e===4&&(h("paired",d,1,0),h("paired wide",n>3.5?2.65:3.3,1,.33),h("paired even",d,1,.58)),r}function Rx(i,t,e){let{active:n,range:[r,s],stride:a,ext:l,reserve:u}=i,h=ac-u,d=ki(h),f=Wn(h),m=a*l,g=Wn(e),x=-ki(e),b=zn.map(S=>Qh(3.17,S)),y=1/0,_=1/0,E=0,w=0;for(let S of n){let A=g*Hn[S]+x*Gn[S],R=x*Hn[S]-g*Gn[S],N=t.radii[S],I=qe(d*A+f*R),P=qe(d*A-f*R),C=t.angle[S],z=np(As((m+.018)*I/N,0,1))-h,L=h-np(As((m+.018)*P/N,0,1)),X=i.supplied?C:z<L?As(C,z,L):0;w+=(X-C)**2;let B=Wn(X)*N,q=ki(X)*N,W=B*A+q*R,$=B*R-q*A,G=qe(W);_=Vn(_,ac-qe(Oi(q+m*R,B+m*A)),ac-qe(Oi(q-m*R,B-m*A))),y=Vn(y,(d*B+f*q)/mn(1e-10,I),(d*B-f*q)/mn(1e-10,P)),N<r||N>s?y=-1:(y=Vn(y,Rs(mn(0,s*s-$*$))-G),qe($)<r&&(y=Vn(y,G-Rs(r*r-$*$)))),b[S]=[(B+mi)*Hn[S]-q*Gn[S],(B+mi)*Gn[S]+q*Hn[S]];let j=Fo(Bi(B-m*A,q-m*R),Jr-i.height),nt=Fo(Bi(B+m*A,q+m*R),Jr-i.height),_t=Oi(q+m*R,B+m*A)-Oi(q-m*R,B-m*A);E+=30*_t**2+240*(nt.p-j.p)**2+120*(nt.k-j.k)**2+60*(nt.a-j.a)**2}return{body:b,maxStride:mn(0,y/l),hip:_,effort:E/mn(1,i.n),retarget:w}}function Px(i,t,[e,n]){if(i.length<3)return 0;let r=i.map(h=>t[h]).sort((h,d)=>h[0]-d[0]||h[1]-d[1]),s=[],a=(h,d)=>{for(;s.length>=d+2;){let f=s[s.length-2],m=s[s.length-1];if((m[0]-f[0])*(h[1]-f[1])-(m[1]-f[1])*(h[0]-f[0])>1e-9)break;s.pop()}s.push(h)};for(let h of r)a(h,0);let l=s.length-1;for(let h=r.length-2;h>=0;h--)a(r[h],l);let u=1/0;for(let h=1;h<s.length;h++){let d=s[h-1],f=s[h],m=f[0]-d[0],g=f[1]-d[1];u=Vn(u,(m*(n-d[1])-g*(e-d[0]))/mn(1e-8,Bi(m,g)))}return u}function Ix(i,t,e){let{stride:n,active:r,n:s,height:a}=i,l=Rx(i,t,e),{body:u,maxStride:h,hip:d,effort:f}=l,m=sp(r,u,Jr-a),g=Px(r,u,m),x=u.map(L=>ni(L,e)),[b,y]=ni(m,e),_=10,E=0,w=0,S=0,A=0,R=0;for(let L=0;L<s;L++){let X=r[L],[B,q]=x[X],W=B-b,$=q-y;if(s===4){let G=r[(L+2)%4],[j,nt]=x[G],_t=(j-B)*$-(nt-q)*W,Ft=mn(.01,Bi(j-B,nt-q));A=mn(A,qe(_t)/Ft),R+=rp(W+j-b,$+nt-y)/16,S+=rp(qe(W)-2.28,qe($)-1.9)/4,w|=1<<(W>0?1:0)+($>0?2:0)}if(s===3){let[G,j]=x[r[(L+1)%s]];E+=qe(j-q)/mn(.01,Bi(G-B,j-q))}for(let G=0;G<L;G++){let[j,nt]=x[r[G]],_t=qe(q-nt),Ft=qe(B-j);_=Vn(_,Bi(_t,mn(0,Ft-2*n*i.ext)))}}let N=Cs(e+i.course-i.yaw),I=Cs(i.yaw+N),P=s===4?1.35:s===3?1.08:1.55,C=mn(0,n-h),z=-.072*qe(N)-.0018*f-.04*l.retarget+.28*Vn(.66,d)+.115*Vn(h-n,1)-1.4*mn(0,P-g)**2-8*mn(0,.26-g)-12*mn(0,.37-_)**2-10*C-4*mn(0,i.reserve-d)-(s===4?3.4*A**2+.7*R+.3*S+(w===15?0:.4):0)+(s===3?.75*E:0);return{yaw:I,offset:Cs(e),turn:N,body:u,travel:x,com:m,margin:g,maxStride:h,clearance:_,lineGap:A,quadrants:s===4&&w===15,effort:f,score:z,template:t.name}}function Dx(i,t){let{stride:e,active:n,height:r,lift:s,heave:a,ext:l}=i,u=1/0,h=-1;for(let d of n){let[f,m]=t.body[d],g=Hn[d]*f+Gn[d]*m-mi,x=Hn[d]*m-Gn[d]*f,b=Wn(zn[d]+t.offset),y=-ki(zn[d]+t.offset);for(let _=0;_<=16;_++){let E=e*l*(_/8-1),w=g+b*E,S=x+y*E,A=Bi(w,S),R=ac-qe(Oi(S,w));for(let N=0;N<=8;N++)R=Vn(R,Fo(A,Jr-r-a+(s+2*a)*N/8).gap);R<u&&(u=R,h=d)}}return{minJoint:u,limitingLeg:h}}function op(i,t={}){let e=Ex(i,t),{active:n,n:r,stride:s,course:a,yaw:l,reserve:u}=e;e.supplied=t.body;let h=Cs(l-a),d=r===4?[1<<n[0]|1<<n[2],1<<n[1]|1<<n[3]]:[];if(r<3){let w=zn.map(S=>Qh(3.17,S));return{mask:i,yaw:Cs(l),course:a,offset:h,turn:0,stride:s,body:w,travel:w.map(S=>ni(S,h)),world:w.map(S=>ni(S,l)),pairs:d,score:0,margin:0,lineGap:0,clearance:0,maxStride:0,minJoint:0,effort:0,feasible:!1,com:[0,0],limitingLeg:-1,ranking:[],template:"hold"}}let f=Cx(e),m=[];function g(w){let S;for(let A of f){let R=Ix(e,A,w);(!S||R.score>S.score)&&(S=R)}m.push(S)}if(g(h),!t.fixed){let w=As(t.steps??24,4,72);for(let S=0;S<w;S++){let A=Cs(S*Zr/w-h);qe(A)>Zr/2&&(A-=Math.sign(A)*Zr),qe(A)>1e-7&&g(h+A)}}let x=m[0];m.sort((w,S)=>S.score-w.score);let b=m[0],y=Dx(e,b),_=m.map(({yaw:w,offset:S,turn:A,score:R,maxStride:N,margin:I,lineGap:P,clearance:C,effort:z,template:L})=>({yaw:w,offset:S,turn:A,score:R,maxStride:N,margin:I,lineGap:P,clearance:C,effort:z,template:L})),E=y.minJoint>=u-1e-6&&b.margin>.06&&b.clearance>.22&&b.maxStride>=s-1e-5;return{...b,...y,mask:i,course:a,stride:s,pairs:d,world:b.body.map(w=>ni(w,b.yaw)),feasible:E,ranking:_,gain:b.score-x.score}}var{min:up,max:Vi,abs:ap,sqrt:cc,PI:Fx}=Math,cp=2*Fx,gi=9.81,lp=6,fp=24,gn=i=>new Float64Array(i),Lx=[3,7,13,40,40,18],Ux=[.45,.48,.45,1,1,.45];var Nx=[0,0,1],dp=(i,t)=>{if(!Number.isFinite(i))throw new Error("MPC requires finite "+t);return i};function Ps(i,t){if(!i||i.length!==6)throw new Error("MPC expects six "+t);for(let e=0;e<6;e++)dp(i[e],t)}function zi(i,t){if(!(i>=0&&Number.isFinite(i)))throw new Error("MPC requires nonnegative finite "+t);return i}function Ox({p:i,v:t,mass:e,inertia:n,targets:r,contacts:s,h:a=.06,mu:l=.78,cap:u=3200,effort:h=.005,wp:d=Lx,wv:f=Ux,terminal:m=1.5}){let g=r?.length;if(!g||g!==s?.length)throw new Error("MPC requires one target per contact interval");if(!Number.isInteger(g)||g>512)throw new Error("Invalid horizon");if(!(e>0&&a>0&&Number.isFinite(e+a)))throw new Error("Invalid mass or step");if(!n||n.length!==3||!n.every(nt=>nt>0&&Number.isFinite(nt)))throw new Error("Expected three positive world inertias in kg m^2");Ps(i,"initial positions"),Ps(t,"initial velocities"),Ps(d,"position weights"),Ps(f,"velocity weights"),zi(m,"terminal weight"),zi(h,"effort"),zi(u,"force cap"),zi(l,"friction");for(let nt=0;nt<6;nt++)zi(d[nt],"position weight"),zi(f[nt],"velocity weight");let x=e*gi,b=a*a,y=.5*b,_=x/n[0],E=x/n[1],w=x/n[2],S=gn(12*(g+1)),A=gn(S.length),R=gn(12),N=new Int32Array(8*g),I=new Int32Array(g+1),P=new Uint8Array(g),C=gn(fp*g),z=gn(C.length),L=gn(8*g),X=gn(L.length),B=gn(L.length),q=gn(L.length),W=gn(3),$=gn(6);A.set(i,0),A.set(t,6),S.set(i,0),S.set(t,6);let G=0,j=0;for(let nt=0;nt<g;nt++){let _t=(nt+1)*12,Ft=r[nt];Ps(Ft.p,"positions"),Ps(Ft.v,"velocities"),S.set(Ft.p,_t),S.set(Ft.v,_t+6),S[_t+5]-=cp*Math.round((S[_t+5]-S[_t-7])/cp);for(let ot=0;ot<3;ot++)W[ot]=.5*(S[_t-12+ot]+S[_t+ot]);let Ht=g-nt,Kt=b*b*(Ht*(4*Ht*Ht-1)/12+(m-1)*(Ht-.5)**2),ee=b*(Ht+m-1);for(let ot=0;ot<6;ot++)$[ot]=Kt*d[ot]+ee*f[ot];let at=gi*gi*($[0]+$[1]+$[2]);for(let ot=0;ot<8;ot++){let xt=s[nt][ot];if(!xt)continue;let It=xt.p??xt,At=xt.normal??Nx,ft=8*nt+ot,Pt=3*ft,Y=zi(xt.fraction??1,"contact fraction");if(Y>1)throw new Error("Contact fraction exceeds one");if(L[ft]=zi(xt.cap??u,"force cap")*Y/x,!L[ft])continue;X[ft]=zi(xt.mu??l,"friction"),B[ft]=h*zi(xt.cost??1,"load penalty");let he=cc(At[0]**2+At[1]**2+At[2]**2);if(!(he>0&&Number.isFinite(he)))throw new Error("Bad contact normal");for(let ht=0;ht<3;ht++)z[Pt+ht]=At[ht]/he,C[Pt+ht]=dp(It[ht]-W[ht],"contact position");let Gt=C[Pt]**2,Zt=C[Pt+1]**2,Vt=C[Pt+2]**2,Ae=_*_*$[3]*(Zt+Vt)+E*E*$[4]*(Gt+Vt)+w*w*$[5]*(Gt+Zt);q[ft]=Vi(1e-8,B[ft]+(at+Ae)/3),N[G++]=ft,P[nt]|=1<<ot}I[nt+1]=G,P[nt]&&j++}return{N:g,h:a,h2:b,hh:y,mg:x,sx:_,sy:E,sz:w,target:S,state:A,lambda:R,active:N,edge:I,mask:P,r:C,normal:z,C:L,Mu:X,e:B,D:q,total:G,stanceSteps:j,wp:d,wv:f,terminal:m}}function tu(i,t,e){let{N:n,h:r,hh:s,sx:a,sy:l,sz:u,state:h,target:d,lambda:f,active:m,edge:g,r:x,e:b,wp:y,wv:_,terminal:E}=i,w=0;for(let S=0;S<n;S++){let A=0,R=0,N=-1,I=0,P=0,C=0;for(let B=g[S];B<g[S+1];B++){let q=m[B],W=3*q,$=t[W],G=t[W+1],j=t[W+2],nt=x[W],_t=x[W+1],Ft=x[W+2];A+=$,R+=G,N+=j,I+=_t*j-Ft*G,P+=Ft*$-nt*j,C+=nt*G-_t*$,w+=b[q]*($*$+G*G+j*j)}let z=S*12,L=z+12,X=S+1===n?E:1;f[0]=gi*A,f[1]=gi*R,f[2]=gi*N,f[3]=a*I,f[4]=l*P,f[5]=u*C;for(let B=0;B<lp;B++){let q=z+B,W=L+B,$=f[B];h[W]=h[q]+r*h[q+6]+s*$,h[W+6]=h[q+6]+r*$;let G=h[W]-d[W],j=h[W+6]-d[W+6];w+=X*(y[B]*G*G+_[B]*j*j)}}if(!e)return .5*w;e.fill(0),f.fill(0);for(let S=n-1;S>=0;S--){let A=12*(S+1),R=S+1===n?E:1;for(let X=0;X<lp;X++){let B=A+X;f[X]+=R*y[X]*(h[B]-d[B]),f[X+6]+=R*_[X]*(h[B+6]-d[B+6])}let N=gi*(s*f[0]+r*f[6]),I=gi*(s*f[1]+r*f[7]),P=gi*(s*f[2]+r*f[8]),C=a*(s*f[3]+r*f[9]),z=l*(s*f[4]+r*f[10]),L=u*(s*f[5]+r*f[11]);for(let X=g[S];X<g[S+1];X++){let B=m[X],q=3*B,W=x[q],$=x[q+1],G=x[q+2],j=b[B];e[q]=N+z*G-L*$+j*t[q],e[q+1]=I+L*W-C*G+j*t[q+1],e[q+2]=P+C*$-z*W+j*t[q+2]}for(let X=0;X<6;X++)f[X+6]+=r*f[X]}return .5*w}function eu(i,t,e,n,r,s,a,l){let u=s[t],h=s[t+1],d=s[t+2],f=e*u+n*h+r*d,m=e-f*u,g=n-f*h,x=r-f*d,b=cc(m*m+g*g+x*x),y=up(l,Vi(0,b<=a*f?f:(f+a*b)/(1+a*a))),_=b>a*y?a*y/b:1;i[t]=u*y+m*_,i[t+1]=h*y+g*_,i[t+2]=d*y+x*_}function hp(i,t,e,n,r){let{active:s,total:a,D:l,normal:u,Mu:h,C:d}=i;for(let f=0;f<a;f++){let m=s[f],g=m*3,x=1/(r*l[m]);eu(n,g,t[g]-x*e[g],t[g+1]-x*e[g+1],t[g+2]-x*e[g+2],u,h[m],d[m])}}function kx(i,t){let{N:e,h:n,mg:r,normal:s,Mu:a,C:l,active:u,total:h,edge:d,stanceSteps:f,target:m}=i,g=gn(i.r.length),x=t&&t.length===g.length?t:null,b=1/(Vi(f,1)*gi*n),y=(m[12*e+6]-m[6])*b,_=(m[12*e+7]-m[7])*b,E=(m[12*e+8]-m[8]+e*n*gi)*b;for(let w=0;w<e;w++)for(let S=d[w];S<d[w+1];S++){let A=u[S],R=3*A,N=1/(d[w+1]-d[w]);x&&Number.isFinite(x[R]+x[R+1]+x[R+2])&&(x[R]||x[R+1]||x[R+2])?eu(g,R,x[R]/r,x[R+1]/r,x[R+2]/r,s,a[A],l[A]):eu(g,R,N*y,N*_,N*E,s,a[A],l[A])}return g}function Bx(i,t,e){let{normal:n,Mu:r,C:s,active:a,total:l}=i,u=0;for(let h=0;h<l;h++){let d=a[h],f=3*d,m=e[f],g=e[f+1],x=e[f+2],b=n[f],y=n[f+1],_=n[f+2],E=b*m+y*g+_*x,w=cc((m-E*b)**2+(g-E*y)**2+(x-E*_)**2);u+=m*t[f]+g*t[f+1]+x*t[f+2]-s[d]*up(0,E-r[d]*w)}return Vi(0,u)}function pp(i){let t=Ox(i),{N:e,total:n,active:r,D:s}=t,a=e*fp,l=i.iterations??24;if(!Number.isInteger(l)||l<0||l>5e4)throw new Error("Invalid iteration count");let u=kx(t,i.warm),h=gn(a),d=gn(a),f=gn(a),m=u.slice(),g=gn(a),x=tu(t,u,h),b=Vi(1,n*.9),y=1,_=1,E=0;g.set(h);for(let R=0;n&&R<l;R++){let N=1/0,I=0;for(let X=0;X<14;X++){hp(t,m,g,d,b),N=tu(t,d,f),_++;let B=0,q=0;I=0;for(let W=0;W<n;W++){let $=r[W],G=$*3,j=s[$];for(let nt=G;nt<G+3;nt++){let _t=d[nt]-m[nt];q+=j*_t*_t,B+=_t*(f[nt]-g[nt]),I=Vi(I,ap(d[nt]-u[nt]))}}if(B>b*q+1e-21)b=Vi(b*1.05,1.1*B/q);else if(N>x+1e-12&&y!==1)y=1,m.set(u),g.set(h);else break}if(!(N<=x+1e-11))break;E++;let P=.5*(1+cc(1+4*y*y)),C=(y-1)/P;for(let X=0;X<a;X++)m[X]=d[X]+C*(d[X]-u[X]),g[X]=f[X]+C*(f[X]-h[X]);let z=u;u=d,d=z;let L=h;if(h=f,f=L,x=N,y=P,b=Vi(.05,.88*b),I<1e-11)break}x=tu(t,u,h),_++,hp(t,u,h,d,b);let w=Bx(t,u,h)/e,S=0;for(let R=0;R<a;R++)S=Vi(S,ap(d[R]-u[R])),u[R]*=t.mg;let A=x/e;if(!Number.isFinite(A+S+w))throw new Error("Non-finite contact solution");return{forces:u,score:A,res:S,gap:w,lower:Vi(0,A-w),iterations:E,calls:_,gate:t.mask,h:t.h,state:t.state}}var{min:mp,max:zx}=Math,Vx=i=>i-Math.floor(i);function Hx(i,t,e,n){if(!t.length)return;let r=9.81,s=i.d.subtree_com,a=i.ax/r,l=i.ay/r,u=t.reduce((x,b)=>x+i.fit[b][2],0)/t.length,h=s[5]-u,d=s[3]-h*a,f=s[4]-h*l,m=t.slice(),g;for(;;){let x=m.length,b=0,y=0;for(let I of m)b+=i.fit[I][0]/x,y+=i.fit[I][1]/x;let _=.01,E=.01,w=0;for(let I of m){let P=i.fit[I][0]-b,C=i.fit[I][1]-y;_+=P*P,w+=P*C,E+=C*C}let S=_*E-w*w,A=((d-b)*E-(f-y)*w)/S,R=((f-y)*_-(d-b)*w)/S;g=m.map(I=>1/x+A*(i.fit[I][0]-b)+R*(i.fit[I][1]-y));let N=mp(...g);if(N>=0||x===1)break;m.splice(g.indexOf(N),1)}m.forEach((x,b)=>{let y=mp(3200,zx(0,g[b])*i.mass*r),_=n+3*x;e[_]=y*a,e[_+1]=y*l,e[_+2]=y})}function gp(i){let t=performance.now(),e=i.p,n=e.T/12,r=new Uint8Array(12),s=new Float64Array(288);for(let a=0;a<12;a++){let l=[];for(let u of i.active){let h=i.air[u],d=h?h.start+h.dur-i.t:0,f=i.moving?Vx(e.phase[u]+e.duty-i.phase)*e.T:1/0;i.moving&&!h&&f>e.T-.00201&&(f=0),h&&f<d&&(f+=e.T);let m=a*n;m+1e-8<d||m>=f&&m<f+e.T*(1-e.duty)||(r[a]|=1<<u,l.push(u))}Hx(i,l,s,24*a)}i.plan={classic:!0,p:e,gate:r,forces:s,h:n,lead:0,score:0,iterations:0},i.lastMS=performance.now()-t,i.next=i.tick+20,i.reselect=!1,i.solved++}var{sin:Qe,cos:hn,atan2:uc,asin:_p,hypot:Kr,min:Sn,max:Mn,abs:ii,PI:ou,sqrt:pT}=Math,Gx=2*ou,nu=i=>i*i*i*(10+i*(-15+6*i)),iu=i=>i-Math.floor(i),$e=i=>uc(Qe(i),hn(i)),Is=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],Wx=[12e4,21e4,167e3,1e5],Xx=[6e3,14500,10300,5200],ru=i=>uc(2*(i[3]*i[6]+i[4]*i[5]),1-2*(i[5]*i[5]+i[6]*i[6])),su=i=>new Float64Array(i),Lo=(i,t,e)=>[i*hn(e)-t*Qe(e),i*Qe(e)+t*hn(e)],lc=(i,t,e)=>i+te(t-i,-e,e),qx=()=>0;function Qr(i,t){let e=an(i).length,n=t.mode||"run",r=t.speed??2.4,[s,a,l,u]=$h(n,e,r,i,t),h=t.course??0,d=t.assist&&t.auto!==!1&&i===189&&!Ui(n),f=t.yaw??0,m=d?f+.5*$e(2*(h-f)):f,g={mode:n,speed:r,course:h,yaw:m,fixed:t.auto===!1||d,period:t.T??s,duty:t.duty??a,lift:t.lift??l,height:n==="strider"?Je:t.hipHeight??Je,heave:t.amp??u},x=op(i,g);if(n==="strider"&&e===3){let b=x.body.map(([y,_])=>{let E=2.42/Kr(y,_);return[y*E,_*E]});x={...x,body:b,template:"tall tripod",maxStride:3.3},x.world=b.map(y=>ni(y,x.yaw)),x.travel=b.map(y=>ni(y,x.yaw-h))}if(e===3&&n==="bound"&&t.hipHeight>Je&&t.auto!==!1){let b=an(i),[y,_]=x.com,E=1/0,w=0;for(let S of b){let A=uc(x.body[S][1]-_,x.body[S][0]-y),[R,N]=b.filter(P=>P!==S).map(P=>(x.body[P][0]-y)*hn(A)+(x.body[P][1]-_)*Qe(A)),I=ii(R-N)+Mn(R,N)*.25;I<E&&(E=I,w=h-A+(x.margin<.45?ou:0))}x.yaw=$e(w),x.world=x.body.map(S=>ni(S,x.yaw)),x.travel=x.body.map(S=>ni(S,x.yaw-h))}return t.basic&&(x.body=Ke.map(b=>[(t.radius||3.17)*hn(b),(t.radius||3.17)*Qe(b)]),x.world=x.body.map(b=>ni(b,x.yaw)),x.travel=x.body.map(b=>ni(b,x.yaw-h))),x}var hc=class extends tc{constructor(t,e={}){let n={mode:"run",mask:255,speed:2.4,auto:!0,yaw:0,course:0,...e},r=Qr(n.mask,n);super(t,n.mask,r.body,{...n,course:void 0,yaw:r.yaw}),this.opts=n,this.pose=r,this.course=n.course,this.ground=n.world?.height||qx,this.mode=n.mode,this.target=n.speed,this.tick=0,this.phase=0,this.cycles=0,this.ang=this.heading=r.yaw,this.rotSpeed=0,this.X=this.q[0],this.Y=this.q[1],this.vx=this.vy=this.ax=this.ay=0,this.zbase=this.q[2],this.zvel=0,this.dest=r.world.map(([s,a])=>[s+this.X,a+this.Y,this.ground(s+this.X,a+this.Y)+ye]),this.air=Array(8).fill(null),this.ref=this.q.slice(7),this.rate=su(32),this.buf2=new t.DoubleBuffer(this.m.nv),this.acc=su(this.m.nv),this.totalClipped=this.totalOff=this.flights=this.offTicks=this.guards=this.solved=this.iterations=0,this.prevContact=!!this.contacts,this.jmin=1/0,this.breach=0,this.posWork=this.negWork=this.u2=0,this.lastMS=0,this.plan=null,this.afterDrop=0,this.guard=!1,this.load=0,this.setup()}destroy(){this.buf2.delete(),super.destroy()}get actualYaw(){return ru(this.q)}get tilt(){return 2*_p(Sn(1,Kr(this.q[4],this.q[5])))}setup(){let t=this.opts;this.choices=Xd(this.mask,this.pose,this.mode,this.target,t),this.p=this.choices[t.index||0]||this.choices[0],this.next=0,this.reselect=!0,this.plan=null,this.heading=this.ang+$e(this.pose.yaw-this.ang),this.cap=t.guard===!1?6:Sn(6,.94*(this.pose.maxStride||2.1)/(this.p.T*this.p.duty)),jr(this.mode)&&(this.cap=Sn(this.cap,Ms(this.mode))),Ui(this.mode)&&(this.cap=Sn(this.cap,this.active.length===8?Ms(this.mode):.35)),this.active.length<3&&(this.cap=0)}command(t={}){Object.assign(this.opts,t),this.mode=this.opts.mode,this.target=this.opts.speed,this.course=this.opts.course,this.pose=Qr(this.mask,{...this.opts,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()}release(t){let e=t&this.mask;if(e===this.mask)return;this.build(e),this.buf2.delete(),this.buf2=new this.M.DoubleBuffer(this.m.nv),this.acc=su(this.m.nv);for(let r=0;r<8;r++)e>>r&1||(this.air[r]=null);this.u.fill(0),this.afterDrop=this.tick,this.prevContact=!!this.contacts,this.offTicks=0;let n={};this.opts.recover&&(this.active.length===3&&(n.mode="bound"),this.active.length===4&&(n.mode="trot")),this.command(n)}detach(t){this.release(this.mask&~(1<<t))}bounce(t,e){let n=t.amp*nu(Sn(1,Kr(this.vx,this.vy)/2.4)),r=Gx*t.freq,s=r*(e-t.mid);return[-n*hn(s),n*r/t.T*Qe(s)]}legAnchor(t,e,n=0){if(this.crossing){let f=this.crossing.anchor(this,t);if(f)return f;let m=this.dest[t].slice();return m.unsafe=!0,m}let r=this.ang+e*this.rotSpeed,s=this.pose.body[t],a=Lo(s[0],s[1],r);this.survey?.treads&&(a[0]*=.8,a[1]*=.8);let l=te(this.target*hn(this.course)-this.vx,-ii(this.ax)*e,ii(this.ax)*e),u=te(this.target*Qe(this.course)-this.vy,-ii(this.ay)*e,ii(this.ay)*e),h=this.X+a[0]+e*(this.vx+.5*l)+hn(this.course)*n,d=this.Y+a[1]+e*(this.vy+.5*u)+Qe(this.course)*n;if(this.survey){let f=this.q[0]-this.X,m=this.q[1]-this.Y,[g,x,b,y]=this.survey.foot(h+f,d+m),_=[g-f,x-m,b+ye];return y===!1&&(_.unsafe=!0),_}return[h,d,this.floor(h,d)+ye]}floor(t,e){return this.ground(t+this.q[0]-this.X,e+this.q[1]-this.Y)}solveFor(t,e=0,n=20){let{q:r,v:s,ang:a,phase:l,X:u,Y:h,vx:d,vy:f,ax:m,ay:g,rotSpeed:x}=this,b=t.T/12,y=[],_=[],E=this.moving,w=a+$e(ru(r)-a),S=uc(2*(r[3]*r[4]+r[5]*r[6]),1-2*(r[4]**2+r[5]**2)),A=_p(te(2*(r[3]*r[5]-r[6]*r[4]),-1,1)),R=Lo(s[3],s[4],w),N=[u,h,r[2],...Lo(S,A,w),w],I=[s[0],s[1],s[2],...R,s[5]],P=new Uint8Array(12),C=Array(8);for(let W of this.active){let $=this.air[W],G=$?Mn(0,$.start+$.dur-this.t):0,j=E?iu(t.phase[W]+t.duty-l)*t.T:1/0;$&&j<G&&(j+=t.T),!$&&j>=t.T-ie-1e-5&&E&&(j=0);let nt=j+t.T*(1-t.duty);C[W]={land:G,lift:j,at:nt,now:$?$.end:this.dest[W],next:E?this.legAnchor(W,nt+t.T*.5*t.duty,e):this.dest[W]}}for(let W=0;W<12;W++){let $=Array(8).fill(null),G=W*b,j=G+b;for(let Ft of this.active){let{land:Ht,lift:Kt,at:ee,now:at,next:ot}=C[Ft];if(!W&&(Ht>1e-8||Kt===0))continue;let xt=Mn(0,Sn(Kt,j)-Mn(G,Ht)),It=Mn(0,j-Mn(G,ee)),At=Sn(1,(xt+It)/b);if(At<1e-6)continue;let ft=xt?at:ot,Pt=Kr(ft[0]-u-G*d,ft[1]-h-G*f);if($[Ft]={p:ft,cap:Sn(3200,9400/Mn(2,Pt-.32)),fraction:At},this.world.asset&&!this.crossing){let[Y,he]=ft,Gt=te(5*(this.floor(Y+.1,he)-this.floor(Y-.1,he)),-.5,.5),Zt=te(5*(this.floor(Y,he+.1)-this.floor(Y,he-.1)),-.5,.5);$[Ft].normal=[-Gt,-Zt,1]}P[W]|=1<<Ft}let[nt,_t]=this.bounce(t,l+j/t.T);y.push($),_.push({p:[u+j*d+.5*j*j*m,h+j*f+.5*j*j*g,this.zbase+nt+this.zvel*j,0,0,a+j*x],v:[d+j*m,f+j*g,_t+this.zvel,0,0,x]})}let z=[12,12,20],L=this.d,X=this.m;for(let W=2;W<2+3*this.active.length;W++){let $=L.xipos[3*W]-r[0],G=L.xipos[3*W+1]-r[1],j=L.xipos[3*W+2]-r[2],nt=X.body_mass[W];z[0]+=nt*(G*G+j*j+.24),z[1]+=nt*($*$+j*j+.24),z[2]+=nt*($*$+G*G+.24)}let B=pp({h:b,mass:this.mass,inertia:z,mu:.78,p:N,v:I,contacts:y,targets:_,iterations:n});this.iterations++;let q=C.reduce((W,$)=>W+($?.next?.unsafe?1:0),0);return{...B,h:b,gate:P,lead:e,p:t,misses:q}}optimize(t){if(jr(this.mode)&&this.opts.classicMPC!==!0)return gp(this);let e=performance.now(),n=null,r=1/0,s=this.reselect&&this.moving&&this.opts.index==null?this.choices:[this.p],a=te(.045*((this.v[0]-this.vx)*hn(this.course)+(this.v[1]-this.vy)*Qe(this.course)),-.075,.075);for(let l of s)for(let u of t&&!this.crossing&&this.opts.probe!==!1?[0,-.1,.1]:[0]){let h=this.solveFor(l,a+u,this.opts.iterations||24),d=1e4*h.misses+h.score+l.penalty+u*u*.2+(l!==this.p&&this.cycles?.18:0);d<r&&(n=h,r=d)}if(!n)throw Error("No finite force solution");this.plan=n,this.p=n.p,this.next=this.tick+20,this.solved++,this.lastMS=performance.now()-e,this.moving&&(this.reselect=!1)}path(){let t=this.opts,e=this.active.length,n=this.t>=.26&&e>=3,r=$e(this.heading-this.ang),s=!this.crossing&&this.clearance?.cap===0,a=!s&&ii(r)>.005&&e>=3,l=n?Sn(this.cap,this.target)*(a?te(1-.65*ii(r),.25,1):1):0,u=t.accel??2.12,h=l*hn(this.course)-this.vx,d=l*Qe(this.course)-this.vy,f=Sn(6,u/Mn(1e-4,Kr(h,d)));this.ax=lc(this.ax,h*f,20*ie),this.ay=lc(this.ay,d*f,20*ie),this.vx+=this.ax*ie,this.vy+=this.ay*ie,this.rotSpeed=n&&!s&&this.crossing?.speed!==0?lc(this.rotSpeed,te(1.6*r,-.39,.39),ie*1.35):0,this.ang+=this.rotSpeed*ie,this.X+=this.vx*ie,this.Y+=this.vy*ie,this.moving=n&&(a||l>.01||Kr(this.vx,this.vy)>.03),this.crossing&&!this.crossing.speed&&(this.moving=!1);let m=this.q[0],g=this.q[1],x=0;if(this.crossing)for(let b of this.active){let y=this.air[b],_=y?y.from[2]+(y.end[2]-y.from[2])*nu(te((this.t-y.start)/y.dur,0,1)):this.dest[b][2];x+=(_-ye)/e}else{x=this.ground(m,g)*.42;for(let b of this.active){let y=Lo(...this.pose.body[b],this.ang);x+=.58*this.ground(m+y[0],g+y[1])/e}}this.zvel=lc(this.zvel,te((this.hipHeight+this.extra+x-this.zbase)*8,-.85,.85),ie*6),this.zbase+=this.zvel*ie,this.moving&&(this.phase+=ie/this.p.T,this.phase>=1&&(this.phase--,this.cycles++,this.reselect=!0))}control(){if(this.symmetric&&this.turning&&this.clocking&&ii($e(this.actualYaw-this.ang))>.08&&this.tick-(this.rebase||0)>60){this.rebase=this.tick;let C=$e(this.actualYaw-this.ang),z=hn(C),L=Qe(C),X=B=>{let q=B[0]-this.X,W=B[1]-this.Y;B[0]=this.X+z*q-L*W,B[1]=this.Y+L*q+z*W};this.ang+=C;for(let B of this.active)X(this.dest[B]),this.air[B]&&(X(this.air[B].from),X(this.air[B].end))}this.path();let t=!1;for(let C of this.active){let z=this.air[C],L=this.p,X=iu(this.phase-L.phase[C]);(z?this.t>=z.start+z.dur:this.moving&&X>=L.duty&&X<L.duty+ie/L.T)&&(t=!0)}(this.tick>=this.next||t)&&this.optimize(t);let{p:e,phase:n,X:r,Y:s,vx:a,vy:l,ang:u,ref:h,rate:d,active:f,acc:m,v:g,q:x}=this,[b]=this.bounce(e,n),y=this.mode==="bound"&&this.opts.hipHeight===Qn?4.55:5,_=this.symmetric&&!this.turning?y:1,E=$e(ru(x)-u),w=te(-1.9*_*E-.14*(g[5]-this.rotSpeed),-Mn(.49,_*.22),Mn(.49,_*.22)),S=-(g[0]-a)*Qe(this.course)+(g[1]-l)*hn(this.course),A=te(-.6*S,-1.1,1.1)*(this.mode==="bound"&&this.symmetric&&this.turning?.25:1);this.clip=0,this.guard=!1;for(let C=0;C<f.length;C++){let z=f[C],L=this.dest[z],X=iu(n-e.phase[z]),B=z*4;if(!this.air[z]&&this.moving&&X>=e.duty&&X<e.duty+ie/e.T+1e-6){let G=e.T*(1-e.duty),j=this.legAnchor(z,G+.5*e.T*e.duty,this.plan.lead),nt=Kr(j[0]-L[0],j[1]-L[1]),_t=Sn(1,5.8/Mn(.01,nt));_t<1&&(j[0]=L[0]+_t*(j[0]-L[0]),j[1]=L[1]+_t*(j[1]-L[1]));let Ft=0;for(let ee=1;ee<7;ee++){let at=ee/7;Ft=Mn(Ft,this.floor((1-at)*L[0]+at*j[0],(1-at)*L[1]+at*j[1])+ye-((1-at)*L[2]+at*j[2]))}let Ht={start:this.t,dur:G,from:L.slice(),end:j,peak:j.peak,lift:e.lift+Sn(.4,Ft*1.3)};this.survey?.treads&&(Ht.lift=.33),this.survey?.cobbles&&(Ht.lift=Mn(.19,Ht.lift));let Kt=!j.unsafe&&!this.crossing&&this.clearance?.flight(this,z,Ht);Kt&&(this.clearance.rejected=Kt),j.unsafe||Kt?(this.holdUntil=this.tick+160,this.rejected=(this.rejected||0)+1):this.air[z]=Ht}let q=this.air[z];if(q){let G=Sn(1,(this.t-q.start)/q.dur),j=nu(G);if(q.peak!==void 0)Po(q,G,L);else{for(let nt=0;nt<3;nt++)L[nt]=q.from[nt]+(q.end[nt]-q.from[nt])*j;L[2]+=q.lift*Qe(ou*G)**2}G>=1&&(this.air[z]=null)}else L[0]+=ie*(w*(L[1]-s)+A*Qe(this.course)),L[1]-=ie*(w*(L[0]-r)+A*hn(this.course));let W=Lo(L[0]-r,L[1]-s,-u),$=h.slice(B,B+4);(this.extra||this.hipHeight>Je||this.opts.hipHeight>Je?di:fi)(z,...W,L[2]-this.zbase-b,h,B);for(let G=0;G<4;G++){let j=B+G,nt=Is[G][0]+.045,_t=Is[G][1]-.045;(h[j]<nt||h[j]>_t)&&(this.guard=!0,this.guards++),h[j]=te(h[j],nt,_t);let Ft=(h[j]-$[G])/ie;m[6+4*C+G]=te((Ft-d[j])/ie,-130,130),d[j]=Ft}}m[0]=this.ax,m[1]=this.ay,f.length&&this.M.mj_mulM(this.m,this.d,this.buf2,m);let R=this.buf2.GetView(),N=this.d.ctrl,I=this.d.qfrc_bias,P=this.plan.forces;for(let C=0;C<f.length;C++){let z=f[C],L=4*z,X=3*z,B=h[L]+Ke[z]+u,q=h[L+1],W=q+h[L+2],$=W+h[L+3],G=hn(B),j=Qe(B),nt=pn*hn($),_t=nt+Dn*hn(W),Ft=_t+Fn*hn(q),Ht=pn*Qe($),Kt=Ht+Dn*Qe(W),ee=Kt+Fn*Qe(q),at=G*P[X]+j*P[X+1],ot=G*P[X+1]-j*P[X],xt=P[X+2],It=[Ft*ot,Ft*xt-ee*at,_t*xt-Kt*at,nt*xt-Ht*at];for(let At=0;At<4;At++){let ft=L+At,Pt=C*4+At,Y=I[6+Pt]+(this.opts.ff??.93)*R[6+Pt]+30*d[ft]-(this.air[z]?0:this.opts.force??1)*It[At]+Wx[At]*(this.opts.kp??(this.plan.classic?.55:1))*(h[ft]-x[7+ft])+Xx[At]*(this.opts.kd??(this.plan.classic?.72:1))*(d[ft]-g[6+ft]),he=g[6+ft],Gt=he<0?x[7+ft]-Is[At][0]:Is[At][1]-x[7+ft];if(Gt<.035+.009*ii(he)&&ii(he)>.25){let Zt=te((.035+.009*ii(he)-Gt)/.032,0,1);Y=(1-Zt)*Y-Zt*Math.sign(he)*ti[At],this.guards++}this.u[ft]=N[Pt]=te(Y,-ti[At],ti[At]),ii(this.u[ft])>=ti[At]-1e-5&&this.clip++}}}step(){this.control(),this.physics(),this.tick++,this.clip&&this.totalClipped++;for(let t of this.active)for(let e=0;e<4;e++){let n=t*4+e,r=this.q[n+7],s=Sn(r-Is[e][0],Is[e][1]-r);this.jmin=Sn(this.jmin,s),s<0&&this.breach++;let a=this.u[n]*this.v[n+6]*ie;this.posWork+=Mn(0,a),this.negWork+=Mn(0,-a),this.u2+=ie*(this.u[n]/ti[e])**2}this.contacts?(this.prevContact&&this.offTicks>10&&!this.fault&&this.flights++,this.offTicks=0,this.prevContact=!0):(this.offTicks++,this.totalOff++)}};var{min:_i,max:Ds,abs:$x,hypot:vp,atan2:yp,sin:Uo,cos:No}=Math,au=i=>$x(yp(Uo(i),No(i)));function Yx(i,t){if(!t.assist)return 1/0;let e=an(i).length,n=t.mode||"run";if(e<3)return 0;if(jr(n)||Ui(n))return _i(Ms(n),Ui(n)&&e<8?.35:1/0);if(n==="strider")return 1.5;if(t.hipHeight>Je)return _i(e===3?.7:e===4?i===85||i===170?1.15:.83:e===5?1.13:e===6&&i===189?1.8:1.6,Ms(n),Ui(n)&&e<8?.35:1/0);if(e===3)return 2.1;if(t.hipHeight===Qn)return e===8||i===189?{run:e===8?4:3.6,stride:e===8?3.2:3.6,trot:3.4,gallop:2.4,bound:2}[n]??2:e===4&&(i&15)===i>>4?{stride:3.2,trot:2.8,run:2.2,gallop:2,bound:1.8}[n]??2:e===4?1.2:e===5?1.75:2.2;let r=(i&15)===i>>4;return e===4&&r?{stride:3.2,trot:2.8,run:2.4,gallop:2.4,bound:2}[n]??2.4:e===4?n==="run"?1.2:2.4:e===5?n==="run"?1.9:2:e===8||i===189||r?{stride:e===8?3.2:3.6,run:4.2,trot:3.4,gallop:e===8?3.2:2.8,bound:2.4}[n]??2.4:n==="bound"?1.5:2.8}function cu(i,t){return t.assist?{...t,speed:_i(t.speed??2.4,Yx(i,t))}:t}function jx(i,t){let e=1/0,n=i.active;for(let r=0;r<=8;r++){let s=i.t+r*.045;for(let a of n){let l=i.air[a],u=i.fit[a],h=a*4,d=u[0],f=u[1];if(l){let m=te((s-l.start)/l.dur,0,1),g=m*m*m*(10+m*(-15+6*m));d=l.from[0]+g*(l.end[0]-l.from[0])+i.q[0]-i.X,f=l.from[1]+g*(l.end[1]-l.from[1])+i.q[1]-i.Y}t[h+2]=r?d-t[h]:0,t[h+3]=r?f-t[h+1]:0,t[h]=d,t[h+1]=f}for(let a=0;a<n.length;a++)for(let l=0;l<a;l++){let u=4*n[a],h=4*n[l],d=t[u]-t[h],f=t[u+1]-t[h+1],m=t[u+2]-t[h+2],g=t[u+3]-t[h+3],x=te((d*m+f*g)/Ds(1e-10,m*m+g*g),0,1);d-=m*x,f-=g*x,e=_i(e,d*d+f*f)}}return Math.sqrt(e)}function Zx(i,t,e){let n=i.p,r=i.pose.body,s=i.course-i.ang,a=No(s)*n.T*(n.duty*.5+.054),l=Uo(s)*n.T*(n.duty*.5+.054),u=_i(i.opts.speed,i.cap);if(u<1.55||i.active.length<4)return 1/0;let h=.235+.075*_i(1,au(i.course-i.opts.course)/.15);for(let d=_i(1.6,u);;d=_i(u,d+.1)){for(let f of i.active)for(let m=0;m<2;m++){let g=m?1:-1,x=r[f][0]+g*a*d,b=r[f][1]+g*l*d;(i.hipHeight>Je?di:fi)(f,x,b,ye-(i.hipHeight??Je),e);let y=Ke[f],_=6*f+3*m,E=Fn*No(e[1]);t[_]=Li*No(y)+E*No(y+e[0]),t[_+1]=Li*Uo(y)+E*Uo(y+e[0]),t[_+2]=Fn*Uo(e[1])}for(let f of i.active)for(let m of i.active)if(f<m)for(let g=0;g<2;g++){let x=6*f+3*g,b=6*m+3*(1-g),y=t[x]-t[b],_=t[x+1]-t[b+1],E=t[x+2]-t[b+2];if(y*y+_*_+E*E<h*h)return d-.1}if(d>=u)return 1/0}}var fc=class{constructor(){this.xy=new Float64Array(32),this.knees=new Float64Array(48),this.ik=new Float64Array(4),this.reach=1/0,this.pads=1/0,this.stress=0,this.observed=0,this.until=this.lossUntil=this.hold=0,this.reason="Ready",this.caution=1/0}redirect(t,e){if(t.active.length<4||vp(t.vx,t.vy)<.35)return;let n=Ds(au(e),au(yp(t.vy,t.vx)-t.opts.course));if(n<.17)return;let r=n>.65,s=r?.72:Ds(.85,2.8-3*n);this.corner=t.t<this.until?_i(this.corner,s):s,this.until=Ds(this.until,t.t+(r?Ds(1.3,t.p.T):.65*t.p.T))}drop(t){this.lossUntil=t.t+Ds(.9,t.p.T),this.stress=0,this.hold=0}update(t){let e=t.active.length;if(this.observed+=(vp(t.v[0],t.v[1])-this.observed)*ie/.18,this.stress+=((t.clip?1:0)-this.stress)*ie/.34,(t.tick%40===0||this.pattern!==t.p)&&(this.pattern=t.p,this.reach=Zx(t,this.knees,this.ik)),t.tick%10===0&&(this.pads=jx(t,this.xy),e>=4&&!Ui(t.mode))){let s=t.tilt,a=t.jointMargin;if(s>.13||a<.035||this.pads<.38||this.stress>.48){let l=s>.21||a<.017||this.pads<.22;this.caution=_i(this.hold>t.t?this.caution:1/0,l?.35:1.35),this.hold=t.t+.42,this.warning=this.pads<.38?"Foot gap":a<.035?"Joint":s>.13?"Tilt":"Torque"}}let n=_i(t.target,t.cap,t.opts.speed);this.reason=n?n<t.opts.speed-.01?"Route":n<t.requested-.01?"Gait":"Cruise":"Brake";let r=(s,a)=>{s<n&&(n=s,this.reason=a)};return r(this.reach,"Knees"),t.loose&&e>=5&&r(2.35,"Support"),t.loose&&e>=4&&t.t<this.lossUntil+2.1&&t.clearance?.fallen?.length&&r(e===4?1.1:1.65,"Debris"),e===3&&!t.symmetric&&r(1.65,"Support"),e>=4&&t.pose.margin<.45&&r(.7,"Support"),t.t<this.until&&r(this.corner,"Turn"),t.t<this.lossUntil&&r(e>=5?1.45:e===4?.9:.28,"Catch"),t.t<this.hold&&r(this.caution,this.warning),n}};var{sin:Jx,cos:Kx,abs:dc,atan2:Qx}=Math,lu=28,hu=i=>new Float64Array(i);function t1(i,t,e){for(let n=0;n<t;n++){let r=n;for(let a=n+1;a<t;a++)dc(i[a][n])>dc(i[r][n])&&(r=a);if(dc(i[r][n])<1e-9)return!1;if(n!==r){let a=i[r];i[r]=i[n],i[n]=a}let s=i[n];for(let a=n+1;a<t;a++){let l=i[a],u=l[n]/s[n];for(let h=n+1;h<=t;h++)l[h]-=u*s[h]}}for(let n=t-1;n>=0;n--){let r=i[n],s=r[t];for(let a=n+1;a<t;a++)s-=r[a]*e[a];if(e[n]=s/r[n],!Number.isFinite(e[n]))return!1}return!0}var pc=class{constructor(t){let{M:e,m:n}=t,r=n.nv;this.mass=new e.DoubleBuffer(r*r),this.jac=[0,1,2].map(()=>new e.DoubleBuffer(r*3)),this.dot=new e.DoubleBuffer(r*3),this.A=Array.from({length:lu},()=>hu(lu)),this.x=hu(lu),this.force=hu(24)}destroy(){for(let t of[this.mass,...this.jac,this.dot])t.delete()}step(t,e,n,r,s,a,l,u){let{M:h,m:d,d:f,active:m,fit:g}=t,{A:x,x:b}=this,y=d.nv,_=18,E=e.length,w=_+3*E;if(m.length!==3||E!==2&&E!==3||!l&&E===2)return!1;h.mj_fullM(d,f,this.mass);let S=this.mass.GetView(),A=f.qfrc_bias,R=f.qvel,N=f.qpos;for(let B=0;B<w;B++)x[B].fill(0);for(let B=0;B<6;B++){for(let q=0;q<_;q++)x[B][q]=S[y*B+q];x[B][w]=-A[B]}for(let B=0;B<3;B++){let q=m[B],W=e.indexOf(q),$=W<0,G=g[q].slice(),j=6+4*B,nt=_+3*W;$||(G[2]-=ye);let _t=this.jac[$?2:W];h.mj_jac(d,f,_t,null,G,4+3*B),h.mj_jacDot(d,f,this.dot,null,G,4+3*B);let Ft=_t.GetView(),Ht=this.dot.GetView();for(let Kt=0;Kt<3;Kt++){let ee=x[j+Kt],at=y*Kt;if(!$)for(let It=0;It<6;It++)x[It][nt+Kt]=-Ft[at+It];let ot=0,xt=0;for(let It=0;It<_;It++)ee[It]=Ft[at+It],ot-=Ht[at+It]*R[It],xt+=ee[It]*R[It];ee[w]=ot+($?l[Kt+6]+50*(l[Kt+3]-xt)+625*(l[Kt]-G[Kt]):0)}x[j+3][j+1]=1,x[j+3][w]=400*(u[q]-N[j+2])-40*R[j+1]}let I=f.xmat,P=Kx(s),C=Jx(s),z=Qx(P*I[12]-C*I[9],P*I[9]+C*I[12]);for(let B=0;B<3;B++){let q=x[_+B],W=B===0?I[14]:B===1?-I[11]:-z,$=0;for(let G=0;G<3;G++)q[3+G]=I[9+3*B+G],$+=q[3+G]*R[3+G];q[w]=100*W+20*((B===2?a:0)-$)}x[_+3][2]=1,x[_+3][w]=r[2]+144*(r[0]-N[2])+24*(r[1]-R[2]);let L=_+4;for(let B=0;B<E-1;B++){let q=x[L++];for(let W=0;W<E;W++)q[_+3*W+2]=(B===W?1:0)-n[B]}for(let B=0;B<E;B++)for(let q=0;q<B;q++){let W=x[L++];for(let $=0;$<2;$++){let G=g[e[B]][$]-g[e[q]][$];W[_+3*B+$]=n[q]*G,W[_+3*q+$]=-n[B]*G}}if(!t1(x,w,b))return!1;this.force.fill(0);for(let B=0;B<E;B++)for(let q=0;q<3;q++)this.force[3*e[B]+q]=b[_+3*B+q];let X=f.ctrl;t.clip=0;for(let B=6;B<_;B++){let q=A[B]+30*R[B];for(let $=0;$<_;$++)q+=S[y*B+$]*b[$];for(let $=0;$<E;$++){let G=this.jac[$].GetView();for(let j=0;j<3;j++)q-=G[j*y+B]*b[_+3*$+j]}let W=ti[(B-6)%4];dc(q)>W&&t.clip++,t.u[4*m[B-6>>2]+(B-6)%4]=X[B-6]=te(q,-W,W)}return!0}};var{cos:ts,sin:Fs,abs:Ls,PI:e1,hypot:xp,max:gr,min:mc,exp:bp,sqrt:Sp}=Math,gc=(i,t,e)=>i+(t-i)*e;function n1(i,t){let e=1/i.dur,n=te((t-i.start)*e,0,1),r=n*(1-n),s=1-2*n,a=[n*n*n*(10+n*(-15+6*n)),30*r*r*e,60*r*s*e*e],l=[64*r*r*r,192*r*r*s*e,384*r*(s*s-r)*e*e],u=[];for(let h=0;h<3;h++)for(let d=0;d<3;d++)u.push((h===0?i.from[d]:0)+(i.end[d]-i.from[d])*a[h]+(d===2?i.lift*l[h]:0));return u}var _c=class{constructor(t,e){this.dyn=new pc(t),this.axis=e;let n=Ke.indexOf(e);this.order=[(n+3)%8,n,(n+5)%8],this.h=t.hipHeight+t.extra,this.floor=t.q[2]-this.h,this.hv=0,this.fv=0,this.clock(this.h<2),this.start=null,this.index=0,this.pos=t.fit.map(r=>r.slice()),this.x=t.q[0],this.y=t.q[1],this.speed=0,this.rate=0,this.hold=[t.d.subtree_com[3],t.d.subtree_com[4]],this.pitches=new Float64Array(8)}clock(t){this.T=t?1.56:this.h<4?1.99:2.45,this.b=this.T/3,this.D=this.T*.28,this.lift=t?.11:this.h<4?.22:.42,this.amp=t?.012:this.h<4?.028:.052}destroy(){this.dyn.destroy()}anchor(t,e,n){let[r,s]=t.pose.body[e].map(h=>h*(this.steep?.82:1)),a=t.ang+this.rate*n,l=ts(a),u=Fs(a);return[this.x+n*t.vx+l*r-u*s,this.y+n*t.vy+u*r+l*s]}pair(t){let e=this.order[(t+1)%3],n=this.order[(t+2)%3];return[e,n,t%3===0?.61:t%3===2?.39:.5]}step(t){let e=t.hipHeight,n=Ls(e-this.h)<.035&&Ls(this.hv)<.04;if(this.start===null){let ht=e-this.h;this.hv+=te(te(4*ht,-1,1)-this.hv,-2*ie,2*ie),Ls(ht)<.002&&Ls(this.hv)<.015?(this.h=e,this.hv=0):this.h+=ie*this.hv,t.extra=this.h-t.hipHeight,this.clock(this.h<2.5)}let{b:r,D:s,order:a,pos:l,T:u,axis:h}=this,d=$e((t.opts.auto?t.course-h:t.opts.yaw)-t.ang),f=n&&t.target>.01;f&&this.start===null&&(this.start=t.t+.9);let m=this.start===null?-99:t.t-this.start,g=this.h<2.5?.65:this.h<4?.82:t.opts.auto?1.08:.74;if(t.tick%50===0){let ht=t.ang+h,Dt=0;for(let fe of[-2,0,2,3.5,4.5]){let ne=t.q[0]+fe*ts(ht),V=t.q[1]+fe*Fs(ht);Dt=gr(Dt,xp(t.ground(ne+.5,V)-t.ground(ne-.5,V),t.ground(ne,V+.5)-t.ground(ne,V-.5)))}Dt>.29&&(this.slowUntil=t.t+4),this.steep=this.h>3&&t.t<this.slowUntil}let x=f?mc(t.target,g,this.steep?.52:this.rough?.65:1/0)*gr(0,1-Ls(d)*1.5):0;this.speed+=te(x-this.speed,-.55*ie,.36*ie),this.rate+=te((f?te(d*.95,-.205,.205):0)-this.rate,-.23*ie,.23*ie),t.ang+=ie*this.rate,t.rotSpeed=this.rate;let b=t.opts.auto?t.ang+h:t.course;if(t.vx=this.speed*ts(b),t.vy=this.speed*Fs(b),this.x+=ie*t.vx,this.y+=ie*t.vy,t.X=t.q[0],t.Y=t.q[1],t.limitSpeed=x,t.turning=Ls(d)>.15,t.moving=this.start!==null,t.stage=t.turning?"Align":this.speed+.05<x?"Accelerate":f?"Cruise":"Brake",t.phase=this.start===null?0:(this.index*r+gr(0,m))/u%1,t.p.T=u,t.p.duty=1-s/u,t.p.lift=this.steep?.25:this.lift,a.forEach((ht,Dt)=>t.p.phase[ht]=(Dt/3+1-t.p.duty)%1),this.start!==null&&m<0&&(t.phase=1+m/u),t.governor.observed=this.speed,t.governor.reason=t.turning?"Align":this.rough?"Terrain":f?"Stride":"Brake",t.governor.pads=mc(...a.map((ht,Dt)=>xp(l[ht][0]-l[a[(Dt+1)%3]][0],l[ht][1]-l[a[(Dt+1)%3]][1]))),this.start!==null&&!f&&this.speed<.04&&!t.air.some(Boolean)){t.M.mj_subtreeVel(t.m,t.d);let ht=t.d.subtree_com,Dt=t.d.subtree_linvel,fe=t.d.subtree_angmom,ne=Sp(9.81*gr(1,ht[5]-this.floor));this.hold=[ht[3]+(Dt[3]*(ht[5]-this.floor)+fe[4]/t.mass)/ne,ht[4]+(Dt[4]*(ht[5]-this.floor)-fe[3]/t.mass)/ne],this.x=t.q[0],this.y=t.q[1],this.speed=this.rate=0,this.start=null,this.index=0,this.did=!1,m=-99,this.center=[0,1].map(V=>a.reduce((U,Q)=>U+t.fit[Q][V],0)/3)}if(this.start===null&&this.center){for(let ht=0;ht<2;ht++)this.hold[ht]+=te((this.center[ht]-this.hold[ht])*2,-.42,.42)*ie;[this.x,this.y]=this.hold}let y=a[this.index%3];if(m>=-1e-8&&!this.did&&a.some(ht=>ht!==y&&t.fz[ht]<40)&&(this.start+=ie,m-=ie),m>=-1e-8&&!this.did){let ht=this.anchor(t,y,(s+u)/2),[Dt,fe,ne,V]=t.survey?.foot(...ht)??[...ht,t.ground(...ht)];ht[0]=Dt,ht[1]=fe,ht[2]=ne+ye;let U=t.fit[y].slice();t.air[y]={from:U,end:ht,tripod:!0,lift:t.p.lift,start:this.start,dur:s};let Q=t.clearance?.flight(t,y,t.air[y]);Q||V===!1?(Q&&(t.clearance.rejected=Q),t.holdUntil=t.tick+240,t.rejected=(t.rejected||0)+1,t.air[y]=null,this.speed=0,this.start=t.t+.65,m=-.65,this.x=t.q[0],this.y=t.q[1],this.hold=[t.q[0],t.q[1]]):this.did=!0}m>=s&&t.air[y]&&(l[y]=t.dest[y]=t.air[y].end,t.air[y]=null);let _=t.air[y],E=_?n1(_,t.t):null;E&&(t.dest[y]=E.slice(0,3));let w=this.index,{d:S}=t;t.M.mj_subtreeVel(t.m,S);let A=S.subtree_com,R=S.subtree_linvel,N=S.subtree_angmom;for(let ht of a)!t.air[ht]&&t.fz[ht]>40&&(l[ht]=t.fit[ht].slice());let I=this.h-.32,P=Sp(9.81/I),C=A[3]+(R[3]*(A[5]-this.floor)+N[4]/t.mass)/(I*P),z=A[4]+(R[4]*(A[5]-this.floor)-N[3]/t.mass)/(I*P),L=(ht,Dt)=>{let[fe,ne,V]=this.pair(ht);return[gc(Dt[ne][0],Dt[fe][0],V),gc(Dt[ne][1],Dt[fe][1],V)]},X=l.slice(),B=-(r-s)*.5-m,q=bp(-P*gr(B,0)),W=this.hold[0]*(1-q),$=this.hold[1]*(1-q);for(let ht=0;ht<10;ht++){let[Dt,fe]=L(w+ht,X),ne=bp(-P*gr(0,B+r));W+=Dt*(q-ne),$+=fe*(q-ne),q=ne;let V=a[(w+ht)%3];X[V]=ht===0&&this.did?_?.end??l[V]:this.anchor(t,V,ht*r-m+.5*(s+u)),B+=r}let G=L(w,X);W+=q*G[0],$+=q*G[1];let j=4.8,[nt,_t,Ft]=this.pair(w),[Ht,Kt]=L(w,l),ee=j*(C-W),at=j*(z-$),ot,xt;if(_){let ht=l[nt][0]-l[_t][0],Dt=l[nt][1]-l[_t][1],fe=te(Ft+(ee*ht+at*Dt)/(ht*ht+Dt*Dt),.1,.9);ot=[nt,_t],xt=[fe,1-fe]}else{let[ht,Dt]=m<0?this.hold:L(w+1,l),fe=te(m<0?-m/.45:(m-s)/(r-s),0,1);Ht=gc(Ht,ht,fe)+ee,Kt=gc(Kt,Dt,fe)+at;let[ne,V,U]=a.map(Mt=>l[Mt]),Q=ne[0]-U[0],dt=ne[1]-U[1],yt=V[0]-U[0],st=V[1]-U[1],Bt=Q*st-dt*yt,Ct=((Ht-U[0])*st-(Kt-U[1])*yt)/Bt,jt=(Q*(Kt-U[1])-dt*(Ht-U[0]))/Bt;ot=a,xt=[Ct,jt,1-Ct-jt].map(Mt=>te(Mt,.02,.9));let Jt=xt.reduce((Mt,Nt)=>Mt+Nt);xt=xt.map(Mt=>Mt/Jt)}let It=2*e1/r,At=this.steep?.028:this.amp,ft=It*(m-s*.5),Pt=m<-(r-s)*.5?[this.h-At,0,0]:[this.h+At*ts(ft),-At*It*Fs(ft),-At*It*It*ts(ft)],Y=a.map(ht=>(t.air[ht]?.end??l[ht])[2]-ye),he=mc(...Y),Gt=gr(...Y);this.rough=Gt-he>.3;let Zt=Y.reduce((ht,Dt)=>ht+Dt,0)/3,Vt=t.survey?.treads?Zt:mc(he+.035,Zt);this.fv+=te(te(3*(Vt-this.floor),-.5,.5)-this.fv,-ie,ie),this.floor+=ie*this.fv,Pt[0]+=this.floor,Pt[1]+=this.hv+this.fv,t.zbase=Pt[0];let Ae=this.pitches;for(let ht of a){let Dt=ht===y&&E?E:l[ht],fe=Dt[0]-t.q[0],ne=Dt[1]-t.q[1],V=[];di(ht,fe*ts(t.ang)+ne*Fs(t.ang),ne*ts(t.ang)-fe*Fs(t.ang),Dt[2]-Pt[0],V),Ae[ht]=V[1]}if(this.dyn.step(t,ot,xt,Pt,t.ang,this.rate,E,Ae)||(t.fault="Tripod dynamics"),!t.plan||t.tick%12===0){let ht=t.plan??={h:.12,gate:new Uint8Array(12),forces:new Float64Array(288)};ht.forces.fill(0);for(let Dt=0;Dt<12;Dt++){let fe=m+ht.h*Dt,ne=Math.floor(fe/r),V=fe-ne*r,U=fe>=0&&V<s?a[(w+ne)%3]:-1;ht.gate[Dt]=U<0?t.mask:t.mask&~(1<<U);for(let Q of a){let[dt,,yt]=this.pair(w+gr(0,ne)),st=U<0?1/3:Q===U?0:Q===dt?yt:1-yt;ht.forces[24*Dt+3*Q+2]=Dt?st*t.mass*9.81:this.dyn.force[Q*3+2]}}}m+ie>=r-1e-8&&(this.start+=r,this.index++,this.index%3===0&&t.cycles++,this.did=!1)}};var vc=class extends hc{control(){if(super.control(),!(!this.loose||this.active.length!==4||this.opts.brakeGuard===!1)){this.clip=0;for(let t=0;t<this.active.length;t++)for(let e=0;e<4;e++){let n=4*this.active[t]+e,r=this.q[7+n],s=this.v[6+n],a=s<0?r-Eo[e][0]:Eo[e][1]-r,l=1.5*(s*s*.5/[34,30,32,33][e]+Math.abs(s)*.004)+.025;if(a<l&&Math.abs(s)>.08){let u=te((l-a)/.055,0,1);this.u[n]=this.d.ctrl[4*t+e]=(1-u)*this.u[n]-u*Math.sign(s)*ti[e],this.guards++}Math.abs(this.u[n])>=ti[e]-1e-5&&this.clip++}}}legAnchor(t,e,n=0){let r=super.legAnchor(t,e,n),s=this.p;if(r.unsafe||!this.loose||!this.opts.assist||!this.opts.recover||this.mode!=="run"||this.active.length<5||!this.clearance?.loose?.length||this.crossing)return r;let a=s.T*(1-s.duty);if(Math.abs(e-(a+.5*s.T*s.duty))>1e-6)return r;let l=h=>this.clearance.flight(this,t,{start:this.t,dur:a,from:this.dest[t].slice(),end:h,lift:s.lift}),u=l(r);if(!u||u.box.id>=0)return r;for(let h of[-.24,.24,-.44,.44,-.62,.62]){let d=super.legAnchor(t,e,n+h);if(!d.unsafe&&!l(d))return d}return r}command(t={}){let e=this.p;this.capture=null;let n=this.loose&&this.tick>this.afterDrop&&this.moving&&this.mode==="run"&&this.active.length>=5;super.command(t),n&&this.mode==="run"&&this.opts.recover&&this.opts.assist&&this.opts.catchStep!==!1?this.transfer(e):this.exchange?.start!==this.tick&&(this.exchange=null)}transfer(t){this.phase=(1+this.phase+this.p.duty-t.duty)%1,this.p={...this.p,phase:t.phase};let e=this.active.filter(r=>t.phase[r]===0).length;if(Math.min(e,this.active.length-e)<2)return;let n=[this.p];for(let r of this.choices)n.some(s=>s.duty===r.duty&&s.T===r.T)||n.push({...r,phase:t.phase});this.choices=n}release(t){let e=this.mask,n=this.exchange?.start===this.tick?this.exchange.prior:this.p;if(super.release(t),e===this.mask||!this.opts.recover||this.opts.catchStep===!1||(this.exchange=null,this.opts.assist&&this.moving&&this.active.length>=5&&n.phase.every(s=>s===0||s===.5)&&(this.exchange={start:this.tick,prior:n}),this.active.length!==4||this.mode!=="trot")||this.mask>>4===(this.mask&15))return;let r=s=>this.active.reduce((a,l)=>{let u=this.air[l],h=u&&u.start+u.dur-this.t>.16,d=this.dest[l],f=d[0]-this.X,m=d[1]-this.Y,g=this.pose.body[l],x=Math.cos(this.ang),b=Math.sin(this.ang),y=(x*g[0]-b*g[1]-f)*this.vx+(b*g[0]+x*g[1]-m)*this.vy+(h?2:0);return a+(s.phase[l]===0?y:0)},0);this.capture={start:this.tick,heading:this.heading,choices:this.choices},this.choices=[...this.choices].sort((s,a)=>r(a)-r(s)).slice(0,1),this.p=this.choices[0],this.phase=.28,this.heading=this.ang;for(let s of this.active){let a=this.air[s],l=this.dest[s];if(!a||a.start+a.dur-this.t<.09)continue;let u=this.floor(l[0],l[1])+ye,h=Math.max(.14,Math.sqrt(Math.max(0,l[2]-u))*.33),d=l[0]+.18*this.vx,f=l[1]+.18*this.vy,m=[d,f,this.floor(d,f)+ye];if(this.survey){let x=this.q[0]-this.X,b=this.q[1]-this.Y,[y,_,E,w]=this.survey.foot(d+x,f+b);if(w===!1)continue;m=[y-x,_-b,E+ye]}let g={start:this.t,dur:h,lift:0,from:l.slice(),end:m};this.clearance?.flight(this,s,g)||(this.air[s]=g)}}path(){let t=this.exchange;t&&this.tick===t.start&&(this.mode==="run"||this.mode==="stride"?this.transfer(t.prior):this.exchange=null);let e=this.capture;if(e){let n=(this.tick-e.start)*ie;n>.7&&(this.choices=e.choices),n>=1.5&&(this.heading=e.heading,this.capture=null)}super.path(),this.exchange&&((this.tick-t.start)*ie<this.p.T?this.reselect=!1:this.exchange=null)}};var{sin:Mp,cos:wp,abs:Oo,min:Hi,hypot:yc,PI:Ep}=Math;function Us(i){return an(i).length!==3?null:Ke.find((t,e)=>i>>e&1&&i>>(e+3)%8&1&&i>>(e+5)%8&1)??null}function Tp(i,t){if(!t.assist||t.auto===!1||!["bound","strider"].includes(t.mode))return null;let e=Us(i);return e===null?null:$e((t.course??0)-e)}function i1(i,t){return t.assist&&t.speed>2.4&&an(i).length===4&&Qr(i,t).minJoint<.12}var Ap=class extends vc{constructor(t,e={}){let n=e.mask??255,r=e.speed??2.4;e.hipHeight==null&&e.mode==="strider"&&(e={...e,hipHeight:ec}),e=cu(n,e);let s=Tp(n,e),a=i1(n,e);super(t,s!==null?{...e,yaw:s,auto:!1}:a?{...e,speed:2.4}:e),s!==null&&(this.opts.auto=!0,this.opts.yaw=e.yaw??0),this.requested=r,this.governor=new fc,this.stage="Ready",this.limitSpeed=Hi(this.cap,this.target),this.aimYaw=this.heading,this.ramp=this.limitSpeed,this.changeTick=-1e4,this.aligned=this.driftTime=0,this.tripod(s)}tripod(t){let e=this.active.length===3&&this.mode==="bound"&&this.hipHeight===ec;if(this.symmetric=e||t!==null||!!(this.opts.assist&&this.opts.auto===!1&&(this.mode==="strider"||this.mode==="bound")&&Us(this.mask)!==null),this.clocking=!1,this.mode==="strider"){this.primary=this.p,this.cap=Hi(this.cap,1.5);return}if(this.primary=null,!this.symmetric)return;let n=this.opts.hipHeight===Qn;this.p={...this.p,T:.48,duty:n?.49:.56,mid:n?.245:.28,freq:1,amp:.08,lift:n?.12:.14,name:"Axial bound",phase:Array(8).fill(0)},this.choices=[this.p],this.primary=this.p}command(t={}){if((t.mode!==void 0||t.speed===0)&&(this.pendingSlew=null),t.speed===0&&t.mode===void 0&&(this.capture||this.exchange||this.boundUntil!=null||this.braced)){this.requested=this.target=this.opts.speed=0;return}let e=this.aimYaw,n=this.mode,r=this.opts.course;(t.mode!==void 0||t.course!==void 0||t.speed!==void 0)&&(this.braced=!1,this.boundUntil=null),this.requested=t.speed??this.requested;let s=cu(this.mask,{...this.opts,...t,speed:this.requested});super.command({...t,speed:s.speed});let a=Tp(this.mask,this.opts);if(this.opts.assist&&this.active.length===4&&this.pose.minJoint<.12&&this.target>2.4?(this.target=this.opts.speed=2.4,this.pose=Qr(this.mask,{...this.opts,speed:2.4,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()):a!==null&&(this.pose=Qr(this.mask,{...this.opts,auto:!1,yaw:a}),this.setup()),this.tripod(a),this.aimYaw=this.heading,!this.opts.assist)return;if(t.course!==void 0&&this.governor.redirect(this,this.opts.course-r),this.mode==="strider"&&this.symmetric&&t.speed===0){this.turning=!1;return}(this.tick>0&&n==="bound"&&this.mode==="strider"&&this.symmetric||Oo($e(e-this.heading))>.1||Oo($e(this.actualYaw-this.heading))>.14)&&this.startTurn()}slew(t){if(this.braced)return;if(!this.opts.assist||this.active.length<3)return this.command(t);if(this.capture||this.boundUntil!=null||this.exchange){this.pendingSlew={...this.pendingSlew,...t};return}let{p:e,phase:n,clocking:r,primary:s,symmetric:a,turning:l,changeTick:u}=this,h=t.course!==void 0||t.yaw!==void 0;if(this.command(t),t.hipHeight!=null&&(this.mode==="run"||this.mode==="gallop")&&this.active.length>=6)this.p={...e,lift:this.p.lift,amp:this.p.amp};else if(t.hipHeight!=null&&a&&!r&&this.mode==="bound"){this.reselect=!1;return}else this.p=e;this.phase=n,this.reselect=!1,this.active.length>3?(this.slewUntil=this.tick+Math.round(Math.max(1.3,e.T)/ie),h&&(this.steerUntil=this.slewUntil)):(a||!this.opts.auto&&Us(this.mask)!==null)&&(this.symmetric=!0,this.primary=t.hipHeight!=null?this.primary:s??e,this.clocking=r,this.choices=[e],l&&this.turning&&(this.changeTick=u))}startTurn(){this.changeTick=this.tick,this.aligned=this.driftTime=0,this.turning=!0}release(t){let e=this.mask,n=this.active.length;(e&t)!==e&&(this.pendingSlew=this.steerUntil=this.slewUntil=null);let r=this.active.find(l=>!(t>>l&1)),s=!!this.air[r],a=n===6&&this.mode==="stride"&&this.pose.travel[r]?.[0]>1.6&&yc(this.vx,this.vy)>2.4;super.release(t),!(e===this.mask||!this.opts.assist)&&(this.active.length>=5&&this.opts.recover&&["stride","gallop"].includes(this.mode)&&this.command({mode:"run"}),this.governor.drop(this),this.startTurn(),this.opts.recover&&(a&&this.active.length===5&&(this.command({mode:"bound"}),this.phase=s?.15:.175,this.boundUntil=this.tick+Math.round((2-this.phase)*this.p.T/ie)),n===4&&this.active.length===3&&Us(this.mask)===null&&this.brace()))}brace(){this.braced=!0,this.pose=Qr(this.mask,{...this.opts,auto:!1,yaw:this.ang,speed:1.65}),this.setup(),this.aimYaw=this.heading;let t=wp(this.ang),e=Mp(this.ang);for(let n of this.active){let r=this.air[n];if(!r||r.peak!==void 0)continue;let s=r.start+r.dur-this.t;if(s<.18)continue;let a=this.pose.body[n],l=r.end,u=(l[0]+this.X+t*a[0]-e*a[1]+this.vx*(s+.18))*.5,h=(l[1]+this.Y+e*a[0]+t*a[1]+this.vy*(s+.18))*.5;if(yc(u-l[0],h-l[1])>3*s)continue;let d=this.q[0]-this.X,f=this.q[1]-this.Y,[m,g,x,b]=this.survey?.foot(u+d,h+f)??[u+d,h+f,this.floor(u,h)];if(b===!1)continue;let y=[m-d,g-f,x+ye],_=(this.t-r.start)/r.dur,E=_*_*_*(10+_*(-15+6*_)),w=r.from.map((A,R)=>A-(y[R]-l[R])*E/(1-E)),S={...r,from:w,end:y};this.clearance?.flight(this,n,S)||(this.air[n]=S)}}bounce(t,e){if(!this.symmetric||t!==this.primary||!this.moving)return super.bounce(t,e);let n=2*Ep*(e-t.mid);return[-t.amp*wp(n),t.amp*2*Ep/t.T*Mp(n)]}switchClock(t){this.choices=[this.p=t],this.phase=0,this.next=0}pivot(){let t=Array(8).fill(0),e=this.active.indexOf(Ke.indexOf(Us(this.mask))),n=this.opts.auto&&this.mode==="bound"&&this.opts.hipHeight===Qn,r=$e(this.aimYaw-this.actualYaw)>0!==n?1:2;this.active.forEach((s,a)=>t[s]=(a+3-e)*r%3/3),this.switchClock({...this.primary,T:.48,duty:n?.5:.67,amp:0,lift:n?.07:.075,phase:t,name:"Pivot steps"}),this.clocking=!0}optimize(t){super.optimize(this.mode==="strider"?!1:t)}destroy(){this.stride?.destroy(),this.stride=null,super.destroy()}control(){if(this.mode==="strider"&&this.symmetric)return this.stride??=new _c(this,Us(this.mask)),this.stride.step(this);this.stride&&(this.stride.destroy(),this.stride=null,this.lowerStride=!1,this.X=this.q[0],this.Y=this.q[1],this.zbase=this.q[2],this.zvel=0,this.ref.set(this.q.subarray(7)),this.rate.fill(0),this.dest=this.fit.map(r=>r.slice()),this.air.fill(null),this.extra=0,this.plan=null,this.phase=0,this.moving=!1);let t=this.target,e=this.course;if(this.boundUntil!=null&&this.tick>=this.boundUntil){let r=this.pendingSlew;this.exchange=null,this.command({mode:"run"}),this.phase=0,this.pendingSlew=r,this.course=e,this.target=t}if(this.pendingSlew&&!this.capture&&this.boundUntil==null&&!this.exchange){let r=this.pendingSlew;this.pendingSlew=null,this.slew(r),this.target=t,this.course=e}this.pendingSlew?.speed!=null&&(this.target=Hi(this.target,this.pendingSlew.speed)),this.braced&&(this.target=0),this.tick<this.steerUntil&&(this.target=Hi(this.target,.72)),!this.opts.auto&&(this.active.length===4||this.active.length===6)&&(this.target=Hi(this.target,2.4));let n=this.symmetric&&!this.opts.auto;n&&(this.target=Hi(this.target,.85)),n&&!this.clocking&&yc(this.vx,this.vy)<.65&&(this.target>.01||Oo($e(this.aimYaw-this.ang))>.005)&&this.pivot(),this.symmetric&&this.turning&&(this.target=Hi(this.target,.28)),super.control(),this.target=t,this.course=e}path(){if(!this.opts.assist||this.active.length<3){this.stage=this.active.length<3?"Brake":"Trial",this.limitSpeed=Hi(this.cap,this.target),super.path();return}let t=this.aimYaw,e=this.active.length,n=Oo($e(t-this.actualYaw)),r=yc(this.vx,this.vy),s=this.cap;this.symmetric&&!this.turning&&(this.mode!=="strider"||this.target>.01)&&(this.driftTime=n>.15?this.driftTime+ie:0,this.driftTime>.32&&this.startTurn());let a=(this.tick-this.changeTick)*ie,l=this.capture?1.5:e===3?.4:.18,u=this.governor,h=u.update(this),d=this.symmetric?.036:.1;if(this.turning){let f=n<d&&this.tilt<.13&&this.jointMargin>.025&&!this.capture&&a>l;this.aligned=f?this.aligned+ie:0,this.symmetric&&r<.6&&!this.clocking&&a>l&&n>d&&this.pivot(),this.aligned>.18&&(!this.clocking||this.mode!=="strider"||this.opts.compact||this.contacts===this.mask&&this.air.every(m=>!m||m.start+m.dur-this.t<.026))&&(this.clocking&&this.opts.auto&&(this.switchClock(this.primary),this.clocking=!1),this.turning=!1)}if(this.turning?(this.ramp=Hi(h,e===3?.28:e===4?.9:1.45),this.stage=a<l?"Catch":"Align"):(this.ramp=Hi(h,this.ramp+ie*1.6),this.stage=h<.01?"Brake":this.ramp+.05<h||r+.15<h?"Accelerate":"Cruise"),this.braced?(u.reason="Brace",this.stage="Brace"):this.turning&&this.ramp<=h&&h>0?u.reason=this.stage:this.ramp+.05<h&&(u.reason="Ramp"),this.tick<this.steerUntil&&this.ramp===.72&&(u.reason="Turn"),this.limitSpeed=this.ramp,this.symmetric||(this.target=this.ramp),this.cap=this.ramp,this.turning&&!this.capture){let f=this.symmetric?.2:e===4?te(this.pose.minJoint+.078,.14,.36):.23;this.heading=this.ang+te($e(this.aimYaw-this.ang),-f/1.6,f/1.6),!this.symmetric&&r>1.55&&(this.heading=this.ang),this.symmetric&&(r>.65||Oo($e(this.ang-this.actualYaw))>.23&&n>d)&&(this.heading=this.ang)}super.path(),this.tick<this.slewUntil&&(this.reselect=!1),!this.capture&&this.turning&&(this.heading=this.aimYaw),this.cap=s}};var r1=(async function(i={}){var t,e=i,n=typeof window=="object",r=typeof WorkerGlobalScope<"u",s=typeof process=="object"&&process.versions?.node&&process.type!="renderer",a=!n&&!s&&!r;if(s){let{createRequire:o}=await import("module");var l=o(import.meta.url)}var u=[],h="./this.program",d=(o,c)=>{throw c},f=import.meta.url,m="";function g(o){return e.locateFile?e.locateFile(o,m):m+o}var x,b;if(s){if(!(typeof process=="object"&&process.versions?.node&&process.type!="renderer"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");var y=process.versions.node,_=y.split(".").slice(0,3);if(_=_[0]*1e4+_[1]*100+_[2].split("-")[0]*1,_<16e4)throw new Error("This emscripten-generated code requires node v16.0.0 (detected v"+y+")");var E=l("fs");f.startsWith("file:")&&(m=l("path").dirname(l("url").fileURLToPath(f))+"/"),b=c=>{c=P(c)?new URL(c):c;var p=E.readFileSync(c);return I(Buffer.isBuffer(p)),p},x=async(c,p=!0)=>{c=P(c)?new URL(c):c;var v=E.readFileSync(c,p?void 0:"utf8");return I(p?Buffer.isBuffer(v):typeof v=="string"),v},process.argv.length>1&&(h=process.argv[1].replace(/\\/g,"/")),u=process.argv.slice(2),d=(c,p)=>{throw process.exitCode=c,p}}else if(a){if(typeof process=="object"&&process.versions?.node&&process.type!="renderer"||typeof window=="object"||typeof WorkerGlobalScope<"u")throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)")}else if(n||r){try{m=new URL(".",f).href}catch{}if(!(typeof window=="object"||typeof WorkerGlobalScope<"u"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");r&&(b=o=>{var c=new XMLHttpRequest;return c.open("GET",o,!1),c.responseType="arraybuffer",c.send(null),new Uint8Array(c.response)}),x=async o=>{if(P(o))return new Promise((p,v)=>{var M=new XMLHttpRequest;M.open("GET",o,!0),M.responseType="arraybuffer",M.onload=()=>{if(M.status==200||M.status==0&&M.response){p(M.response);return}v(M.status)},M.onerror=v,M.send(null)});var c=await fetch(o,{credentials:"same-origin"});if(c.ok)return c.arrayBuffer();throw new Error(c.status+" : "+c.url)}}else throw new Error("environment detection error");var w=console.log.bind(console),S=console.error.bind(console);I(!a,"shell environment detected but not enabled at build time.  Add `shell` to `-sENVIRONMENT` to enable.");var A;typeof WebAssembly!="object"&&S("no native wasm support detected");var R=!1,N;function I(o,c){o||st("Assertion failed"+(c?": "+c:""))}var P=o=>o.startsWith("file://");function C(){var o=zh();I((o&3)==0),o==0&&(o+=4),Pt[o>>2]=34821223,Pt[o+4>>2]=2310721022,Pt[0]=1668509029}function z(){if(!R){var o=zh();o==0&&(o+=4);var c=Pt[o>>2],p=Pt[o+4>>2];(c!=34821223||p!=2310721022)&&st(`Stack overflow! Stack cookie has been overwritten at ${Wt(o)}, expected hex dwords 0x89BACDFE and 0x2135467, but received ${Wt(p)} ${Wt(c)}`),Pt[0]!=1668509029&&st("Runtime error: The application has corrupted its heap memory area (address zero)!")}}class L extends Error{}class X extends L{}class B extends L{constructor(c){super(c),this.excPtr=c;let p=wd(c);this.name=p[0],this.message=p[1]}}var q=!0;(()=>{var o=new Int16Array(1),c=new Int8Array(o.buffer);if(o[0]=25459,c[0]!==115||c[1]!==99)throw"Runtime error: expected the system to be little-endian! (Run with -sSUPPORT_BIG_ENDIAN to bypass)"})();function W(o){Object.getOwnPropertyDescriptor(e,o)||Object.defineProperty(e,o,{configurable:!0,set(){st(`Attempt to set \`Module.${o}\` after it has already been processed.  This can happen, for example, when code is injected via '--post-js' rather than '--pre-js'`)}})}function $(o){return()=>I(!1,`call to '${o}' via reference taken before Wasm module initialization`)}function G(o){Object.getOwnPropertyDescriptor(e,o)&&st(`\`Module.${o}\` was supplied but \`${o}\` not included in INCOMING_MODULE_JS_API`)}function j(o){return o==="FS_createPath"||o==="FS_createDataFile"||o==="FS_createPreloadedFile"||o==="FS_unlink"||o==="addRunDependency"||o==="FS_createLazyFile"||o==="FS_createDevice"||o==="removeRunDependency"}function nt(o,c){typeof globalThis<"u"&&!Object.getOwnPropertyDescriptor(globalThis,o)&&Object.defineProperty(globalThis,o,{configurable:!0,get(){c()}})}function _t(o,c){nt(o,()=>{ve(`\`${o}\` is not longer defined by emscripten. ${c}`)})}_t("buffer","Please use HEAP8.buffer or wasmMemory.buffer"),_t("asm","Please use wasmExports instead");function Ft(o){nt(o,()=>{var c=`\`${o}\` is a library symbol and not included by default; add it to your library.js __deps or to DEFAULT_LIBRARY_FUNCS_TO_INCLUDE on the command line`,p=o;p.startsWith("_")||(p="$"+o),c+=` (e.g. -sDEFAULT_LIBRARY_FUNCS_TO_INCLUDE='${p}')`,j(o)&&(c+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),ve(c)}),Ht(o)}function Ht(o){Object.getOwnPropertyDescriptor(e,o)||Object.defineProperty(e,o,{configurable:!0,get(){var c=`'${o}' was not exported. add it to EXPORTED_RUNTIME_METHODS (see the Emscripten FAQ)`;j(o)&&(c+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),st(c)}})}var Kt,ee,at,ot,xt,It,At,ft,Pt,Y,he,Gt,Zt,Vt=!1;function Ae(){var o=at.buffer;ot=new Int8Array(o),It=new Int16Array(o),xt=new Uint8Array(o),At=new Uint16Array(o),ft=new Int32Array(o),Pt=new Uint32Array(o),Y=new Float32Array(o),he=new Float64Array(o),Gt=new BigInt64Array(o),Zt=new BigUint64Array(o)}I(typeof Int32Array<"u"&&typeof Float64Array<"u"&&Int32Array.prototype.subarray!=null&&Int32Array.prototype.set!=null,"JS engine does not provide full typed array support");function ht(){if(e.preRun)for(typeof e.preRun=="function"&&(e.preRun=[e.preRun]);e.preRun.length;)Et(e.preRun.shift());W("preRun"),Z(Xt)}function Dt(){I(!Vt),Vt=!0,z(),!e.noFSInit&&!D.initialized&&D.init(),de.init(),qr.__wasm_call_ctors(),D.ignorePermissions=!1}function fe(){if(z(),e.postRun)for(typeof e.postRun=="function"&&(e.postRun=[e.postRun]);e.postRun.length;)Lt(e.postRun.shift());W("postRun"),Z(Rt)}var ne=0,V=null,U={},Q=null;function dt(o){ne++,e.monitorRunDependencies?.(ne),o?(I(!U[o]),U[o]=1,Q===null&&typeof setInterval<"u"&&(Q=setInterval(()=>{if(R){clearInterval(Q),Q=null;return}var c=!1;for(var p in U)c||(c=!0,S("still waiting on run dependencies:")),S(`dependency: ${p}`);c&&S("(end of list)")},1e4))):S("warning: run dependency added without ID")}function yt(o){if(ne--,e.monitorRunDependencies?.(ne),o?(I(U[o]),delete U[o]):S("warning: run dependency removed without ID"),ne==0&&(Q!==null&&(clearInterval(Q),Q=null),V)){var c=V;V=null,c()}}function st(o){e.onAbort?.(o),o="Aborted("+o+")",S(o),R=!0;var c=new WebAssembly.RuntimeError(o);throw ee?.(c),c}function Bt(o,c){return(...p)=>{I(Vt,`native function \`${o}\` called before runtime initialization`);var v=qr[o];return I(v,`exported native function \`${o}\` not found`),I(p.length<=c,`native function \`${o}\` called with ${p.length} args but expects ${c}`),v(...p)}}var Ct;function jt(){return e.locateFile?g("mujoco.wasm"):new URL("mujoco.wasm",import.meta.url).href}function Jt(o){if(o==Ct&&A)return new Uint8Array(A);if(b)return b(o);throw"both async and sync fetching of the wasm failed"}async function Mt(o){if(!A)try{var c=await x(o);return new Uint8Array(c)}catch{}return Jt(o)}async function Nt(o,c){try{var p=await Mt(o),v=await WebAssembly.instantiate(p,c);return v}catch(M){S(`failed to asynchronously prepare wasm: ${M}`),P(Ct)&&S(`warning: Loading from a file URI (${Ct}) is not supported in most browsers. See https://emscripten.org/docs/getting_started/FAQ.html#how-do-i-run-a-local-webserver-for-testing-why-does-my-program-stall-in-downloading-or-preparing`),st(M)}}async function le(o,c,p){if(!o&&typeof WebAssembly.instantiateStreaming=="function"&&!P(c)&&!s)try{var v=fetch(c,{credentials:"same-origin"}),M=await WebAssembly.instantiateStreaming(v,p);return M}catch(T){S(`wasm streaming compile failed: ${T}`),S("falling back to ArrayBuffer instantiation")}return Nt(c,p)}function Qt(){return{env:Nd,wasi_snapshot_preview1:Nd}}async function Ot(){function o(F,O){return qr=F.exports,at=qr.memory,I(at,"memory not found in wasm exports"),Ae(),qa=qr.__indirect_function_table,I(qa,"table not found in wasm exports"),_v(qr),yt("wasm-instantiate"),qr}dt("wasm-instantiate");var c=e;function p(F){return I(e===c,"the Module object should not be replaced during async compilation - perhaps the order of HTML elements is wrong?"),c=null,o(F.instance)}var v=Qt();if(e.instantiateWasm)return new Promise((F,O)=>{try{e.instantiateWasm(v,(H,J)=>{F(o(H,J))})}catch(H){S(`Module.instantiateWasm callback failed with error: ${H}`),O(H)}});Ct??=jt();var M=await le(A,Ct,v),T=p(M);return T}class pe{name="ExitStatus";constructor(c){this.message=`Program terminated with exit(${c})`,this.status=c}}var Z=o=>{for(;o.length>0;)o.shift()(e)},Rt=[],Lt=o=>Rt.push(o),Xt=[],Et=o=>Xt.push(o),vt=!0,Wt=o=>(I(typeof o=="number"),o>>>=0,"0x"+o.toString(16).padStart(8,"0")),ct=o=>Pd(o),pt=()=>Dd(),ve=o=>{ve.shown||={},ve.shown[o]||(ve.shown[o]=1,s&&(o="warning: "+o),S(o))},jn=typeof TextDecoder<"u"?new TextDecoder:void 0,nn=(o,c=0,p=NaN)=>{for(var v=c+p,M=c;o[M]&&!(M>=v);)++M;if(M-c>16&&o.buffer&&jn)return jn.decode(o.subarray(c,M));for(var T="";c<M;){var F=o[c++];if(!(F&128)){T+=String.fromCharCode(F);continue}var O=o[c++]&63;if((F&224)==192){T+=String.fromCharCode((F&31)<<6|O);continue}var H=o[c++]&63;if((F&240)==224?F=(F&15)<<12|O<<6|H:((F&248)!=240&&ve("Invalid UTF-8 leading byte "+Wt(F)+" encountered when deserializing a UTF-8 string in wasm memory to a JS string!"),F=(F&7)<<18|O<<12|H<<6|o[c++]&63),F<65536)T+=String.fromCharCode(F);else{var J=F-65536;T+=String.fromCharCode(55296|J>>10,56320|J&1023)}}return T},Zn=(o,c)=>(I(typeof o=="number",`UTF8ToString expects a number (got ${typeof o})`),o?nn(xt,o,c):""),Zi=(o,c,p,v)=>st(`Assertion failed: ${Zn(o)}, at: `+[c?Zn(c):"unknown filename",p,v?Zn(v):"unknown function"]),On=[],kr=0,Ua=o=>{var c=new Br(o);return c.get_caught()||(c.set_caught(!0),kr--),c.set_rethrown(!1),On.push(c),Ka(o),Ud(o)},ys=()=>{if(!On.length)return 0;var o=On[On.length-1];return Ka(o.excPtr),o.excPtr},Jn=0,xs=()=>{St(0,0),I(On.length>0);var o=On.pop();Vh(o.excPtr),Jn=0};class Br{constructor(c){this.excPtr=c,this.ptr=c-24}set_type(c){Pt[this.ptr+4>>2]=c}get_type(){return Pt[this.ptr+4>>2]}set_destructor(c){Pt[this.ptr+8>>2]=c}get_destructor(){return Pt[this.ptr+8>>2]}set_caught(c){c=c?1:0,ot[this.ptr+12]=c}get_caught(){return ot[this.ptr+12]!=0}set_rethrown(c){c=c?1:0,ot[this.ptr+13]=c}get_rethrown(){return ot[this.ptr+13]!=0}init(c,p){this.set_adjusted_ptr(0),this.set_type(c),this.set_destructor(p)}set_adjusted_ptr(c){Pt[this.ptr+16>>2]=c}get_adjusted_ptr(){return Pt[this.ptr+16>>2]}}var zr=o=>Cd(o),vo=o=>{var c=Jn?.excPtr;if(!c)return zr(0),0;var p=new Br(c);p.set_adjusted_ptr(c);var v=p.get_type();if(!v)return zr(0),c;for(var M of o){if(M===0||M===v)break;var T=p.ptr+16;if(Ld(M,v,T))return zr(M),c}return zr(v),c},wh=()=>vo([]),Eh=o=>vo([o]),Th=(o,c)=>vo([o,c]),Na=()=>{var o=On.pop();o||st("no exception to throw");var c=o.excPtr;throw o.get_rethrown()||(On.push(o),o.set_rethrown(!0),o.set_caught(!1),kr++),Jn=new B(c),Jn},Ah=o=>{if(o){var c=new Br(o);On.push(c),c.set_rethrown(!0),Na()}},k=(o,c,p)=>{var v=new Br(o);throw v.init(c,p),Jn=new B(o),kr++,Jn},tt=()=>kr,lt=o=>{throw Jn||(Jn=new B(o)),Jn},it={isAbs:o=>o.charAt(0)==="/",splitPath:o=>{var c=/^(\/?|)([\s\S]*?)((?:\.{1,2}|[^\/]+?|)(\.[^.\/]*|))(?:[\/]*)$/;return c.exec(o).slice(1)},normalizeArray:(o,c)=>{for(var p=0,v=o.length-1;v>=0;v--){var M=o[v];M==="."?o.splice(v,1):M===".."?(o.splice(v,1),p++):p&&(o.splice(v,1),p--)}if(c)for(;p;p--)o.unshift("..");return o},normalize:o=>{var c=it.isAbs(o),p=o.slice(-1)==="/";return o=it.normalizeArray(o.split("/").filter(v=>!!v),!c).join("/"),!o&&!c&&(o="."),o&&p&&(o+="/"),(c?"/":"")+o},dirname:o=>{var c=it.splitPath(o),p=c[0],v=c[1];return!p&&!v?".":(v&&(v=v.slice(0,-1)),p+v)},basename:o=>o&&o.match(/([^\/]+|\/)\/*$/)[1],join:(...o)=>it.normalize(o.join("/")),join2:(o,c)=>it.normalize(o+"/"+c)},et=()=>{if(s){var o=l("crypto");return c=>o.randomFillSync(c)}return c=>crypto.getRandomValues(c)},Tt=o=>{(Tt=et())(o)},Ut={resolve:(...o)=>{for(var c="",p=!1,v=o.length-1;v>=-1&&!p;v--){var M=v>=0?o[v]:D.cwd();if(typeof M!="string")throw new TypeError("Arguments to path.resolve must be strings");if(!M)return"";c=M+"/"+c,p=it.isAbs(M)}return c=it.normalizeArray(c.split("/").filter(T=>!!T),!p).join("/"),(p?"/":"")+c||"."},relative:(o,c)=>{o=Ut.resolve(o).slice(1),c=Ut.resolve(c).slice(1);function p(J){for(var rt=0;rt<J.length&&J[rt]==="";rt++);for(var ut=J.length-1;ut>=0&&J[ut]==="";ut--);return rt>ut?[]:J.slice(rt,ut-rt+1)}for(var v=p(o.split("/")),M=p(c.split("/")),T=Math.min(v.length,M.length),F=T,O=0;O<T;O++)if(v[O]!==M[O]){F=O;break}for(var H=[],O=F;O<v.length;O++)H.push("..");return H=H.concat(M.slice(F)),H.join("/")}},qt=[],zt=o=>{for(var c=0,p=0;p<o.length;++p){var v=o.charCodeAt(p);v<=127?c++:v<=2047?c+=2:v>=55296&&v<=57343?(c+=4,++p):c+=3}return c},ae=(o,c,p,v)=>{if(I(typeof o=="string",`stringToUTF8Array expects a string (got ${typeof o})`),!(v>0))return 0;for(var M=p,T=p+v-1,F=0;F<o.length;++F){var O=o.codePointAt(F);if(O<=127){if(p>=T)break;c[p++]=O}else if(O<=2047){if(p+1>=T)break;c[p++]=192|O>>6,c[p++]=128|O&63}else if(O<=65535){if(p+2>=T)break;c[p++]=224|O>>12,c[p++]=128|O>>6&63,c[p++]=128|O&63}else{if(p+3>=T)break;O>1114111&&ve("Invalid Unicode code point "+Wt(O)+" encountered when serializing a JS string to a UTF-8 string in wasm memory! (Valid unicode code points should be in range 0-0x10FFFF)."),c[p++]=240|O>>18,c[p++]=128|O>>12&63,c[p++]=128|O>>6&63,c[p++]=128|O&63,F++}}return c[p]=0,p-M},ce=(o,c,p)=>{var v=p>0?p:zt(o)+1,M=new Array(v),T=ae(o,M,0,M.length);return c&&(M.length=T),M},re=()=>{if(!qt.length){var o=null;if(s){var c=256,p=Buffer.alloc(c),v=0,M=process.stdin.fd;try{v=E.readSync(M,p,0,c)}catch(T){if(T.toString().includes("EOF"))v=0;else throw T}v>0&&(o=p.slice(0,v).toString("utf-8"))}else typeof window<"u"&&typeof window.prompt=="function"&&(o=window.prompt("Input: "),o!==null&&(o+=`
`));if(!o)return null;qt=ce(o,!0)}return qt.shift()},de={ttys:[],init(){},shutdown(){},register(o,c){de.ttys[o]={input:[],output:[],ops:c},D.registerDevice(o,de.stream_ops)},stream_ops:{open(o){var c=de.ttys[o.node.rdev];if(!c)throw new D.ErrnoError(43);o.tty=c,o.seekable=!1},close(o){o.tty.ops.fsync(o.tty)},fsync(o){o.tty.ops.fsync(o.tty)},read(o,c,p,v,M){if(!o.tty||!o.tty.ops.get_char)throw new D.ErrnoError(60);for(var T=0,F=0;F<v;F++){var O;try{O=o.tty.ops.get_char(o.tty)}catch{throw new D.ErrnoError(29)}if(O===void 0&&T===0)throw new D.ErrnoError(6);if(O==null)break;T++,c[p+F]=O}return T&&(o.node.atime=Date.now()),T},write(o,c,p,v,M){if(!o.tty||!o.tty.ops.put_char)throw new D.ErrnoError(60);try{for(var T=0;T<v;T++)o.tty.ops.put_char(o.tty,c[p+T])}catch{throw new D.ErrnoError(29)}return v&&(o.node.mtime=o.node.ctime=Date.now()),T}},default_tty_ops:{get_char(o){return re()},put_char(o,c){c===null||c===10?(w(nn(o.output)),o.output=[]):c!=0&&o.output.push(c)},fsync(o){o.output?.length>0&&(w(nn(o.output)),o.output=[])},ioctl_tcgets(o){return{c_iflag:25856,c_oflag:5,c_cflag:191,c_lflag:35387,c_cc:[3,28,127,21,4,0,1,0,17,19,26,0,18,15,23,22,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}},ioctl_tcsets(o,c,p){return 0},ioctl_tiocgwinsz(o){return[24,80]}},default_tty1_ops:{put_char(o,c){c===null||c===10?(S(nn(o.output)),o.output=[]):c!=0&&o.output.push(c)},fsync(o){o.output?.length>0&&(S(nn(o.output)),o.output=[])}}},Ce=o=>{st("internal error: mmapAlloc called but `emscripten_builtin_memalign` native symbol not exported")},Yt={ops_table:null,mount(o){return Yt.createNode(null,"/",16895,0)},createNode(o,c,p,v){if(D.isBlkdev(p)||D.isFIFO(p))throw new D.ErrnoError(63);Yt.ops_table||={dir:{node:{getattr:Yt.node_ops.getattr,setattr:Yt.node_ops.setattr,lookup:Yt.node_ops.lookup,mknod:Yt.node_ops.mknod,rename:Yt.node_ops.rename,unlink:Yt.node_ops.unlink,rmdir:Yt.node_ops.rmdir,readdir:Yt.node_ops.readdir,symlink:Yt.node_ops.symlink},stream:{llseek:Yt.stream_ops.llseek}},file:{node:{getattr:Yt.node_ops.getattr,setattr:Yt.node_ops.setattr},stream:{llseek:Yt.stream_ops.llseek,read:Yt.stream_ops.read,write:Yt.stream_ops.write,mmap:Yt.stream_ops.mmap,msync:Yt.stream_ops.msync}},link:{node:{getattr:Yt.node_ops.getattr,setattr:Yt.node_ops.setattr,readlink:Yt.node_ops.readlink},stream:{}},chrdev:{node:{getattr:Yt.node_ops.getattr,setattr:Yt.node_ops.setattr},stream:D.chrdev_stream_ops}};var M=D.createNode(o,c,p,v);return D.isDir(M.mode)?(M.node_ops=Yt.ops_table.dir.node,M.stream_ops=Yt.ops_table.dir.stream,M.contents={}):D.isFile(M.mode)?(M.node_ops=Yt.ops_table.file.node,M.stream_ops=Yt.ops_table.file.stream,M.usedBytes=0,M.contents=null):D.isLink(M.mode)?(M.node_ops=Yt.ops_table.link.node,M.stream_ops=Yt.ops_table.link.stream):D.isChrdev(M.mode)&&(M.node_ops=Yt.ops_table.chrdev.node,M.stream_ops=Yt.ops_table.chrdev.stream),M.atime=M.mtime=M.ctime=Date.now(),o&&(o.contents[c]=M,o.atime=o.mtime=o.ctime=M.atime),M},getFileDataAsTypedArray(o){return o.contents?o.contents.subarray?o.contents.subarray(0,o.usedBytes):new Uint8Array(o.contents):new Uint8Array(0)},expandFileStorage(o,c){var p=o.contents?o.contents.length:0;if(!(p>=c)){var v=1024*1024;c=Math.max(c,p*(p<v?2:1.125)>>>0),p!=0&&(c=Math.max(c,256));var M=o.contents;o.contents=new Uint8Array(c),o.usedBytes>0&&o.contents.set(M.subarray(0,o.usedBytes),0)}},resizeFileStorage(o,c){if(o.usedBytes!=c)if(c==0)o.contents=null,o.usedBytes=0;else{var p=o.contents;o.contents=new Uint8Array(c),p&&o.contents.set(p.subarray(0,Math.min(c,o.usedBytes))),o.usedBytes=c}},node_ops:{getattr(o){var c={};return c.dev=D.isChrdev(o.mode)?o.id:1,c.ino=o.id,c.mode=o.mode,c.nlink=1,c.uid=0,c.gid=0,c.rdev=o.rdev,D.isDir(o.mode)?c.size=4096:D.isFile(o.mode)?c.size=o.usedBytes:D.isLink(o.mode)?c.size=o.link.length:c.size=0,c.atime=new Date(o.atime),c.mtime=new Date(o.mtime),c.ctime=new Date(o.ctime),c.blksize=4096,c.blocks=Math.ceil(c.size/c.blksize),c},setattr(o,c){for(let p of["mode","atime","mtime","ctime"])c[p]!=null&&(o[p]=c[p]);c.size!==void 0&&Yt.resizeFileStorage(o,c.size)},lookup(o,c){throw new D.ErrnoError(44)},mknod(o,c,p,v){return Yt.createNode(o,c,p,v)},rename(o,c,p){var v;try{v=D.lookupNode(c,p)}catch{}if(v){if(D.isDir(o.mode))for(var M in v.contents)throw new D.ErrnoError(55);D.hashRemoveNode(v)}delete o.parent.contents[o.name],c.contents[p]=o,o.name=p,c.ctime=c.mtime=o.parent.ctime=o.parent.mtime=Date.now()},unlink(o,c){delete o.contents[c],o.ctime=o.mtime=Date.now()},rmdir(o,c){var p=D.lookupNode(o,c);for(var v in p.contents)throw new D.ErrnoError(55);delete o.contents[c],o.ctime=o.mtime=Date.now()},readdir(o){return[".","..",...Object.keys(o.contents)]},symlink(o,c,p){var v=Yt.createNode(o,c,41471,0);return v.link=p,v},readlink(o){if(!D.isLink(o.mode))throw new D.ErrnoError(28);return o.link}},stream_ops:{read(o,c,p,v,M){var T=o.node.contents;if(M>=o.node.usedBytes)return 0;var F=Math.min(o.node.usedBytes-M,v);if(I(F>=0),F>8&&T.subarray)c.set(T.subarray(M,M+F),p);else for(var O=0;O<F;O++)c[p+O]=T[M+O];return F},write(o,c,p,v,M,T){if(I(!(c instanceof ArrayBuffer)),c.buffer===ot.buffer&&(T=!1),!v)return 0;var F=o.node;if(F.mtime=F.ctime=Date.now(),c.subarray&&(!F.contents||F.contents.subarray)){if(T)return I(M===0,"canOwn must imply no weird position inside the file"),F.contents=c.subarray(p,p+v),F.usedBytes=v,v;if(F.usedBytes===0&&M===0)return F.contents=c.slice(p,p+v),F.usedBytes=v,v;if(M+v<=F.usedBytes)return F.contents.set(c.subarray(p,p+v),M),v}if(Yt.expandFileStorage(F,M+v),F.contents.subarray&&c.subarray)F.contents.set(c.subarray(p,p+v),M);else for(var O=0;O<v;O++)F.contents[M+O]=c[p+O];return F.usedBytes=Math.max(F.usedBytes,M+v),v},llseek(o,c,p){var v=c;if(p===1?v+=o.position:p===2&&D.isFile(o.node.mode)&&(v+=o.node.usedBytes),v<0)throw new D.ErrnoError(28);return v},mmap(o,c,p,v,M){if(!D.isFile(o.node.mode))throw new D.ErrnoError(43);var T,F,O=o.node.contents;if(!(M&2)&&O&&O.buffer===ot.buffer)F=!1,T=O.byteOffset;else{if(F=!0,T=Ce(c),!T)throw new D.ErrnoError(48);O&&((p>0||p+c<O.length)&&(O.subarray?O=O.subarray(p,p+c):O=Array.prototype.slice.call(O,p,p+c)),ot.set(O,T))}return{ptr:T,allocated:F}},msync(o,c,p,v,M){return Yt.stream_ops.write(o,c,0,v,p,!1),0}}},Ue=async o=>{var c=await x(o);return I(c,`Loading data file "${o}" failed (no arrayBuffer).`),new Uint8Array(c)},Pe=(...o)=>D.createDataFile(...o),oe=o=>{for(var c=o;;){if(!U[o])return o;o=c+Math.random()}},Ne=[],Ee=(o,c,p,v)=>{typeof Browser<"u"&&Browser.init();var M=!1;return Ne.forEach(T=>{M||T.canHandle(c)&&(T.handle(o,c,p,v),M=!0)}),M},dn=(o,c,p,v,M,T,F,O,H,J)=>{var rt=c?Ut.resolve(it.join2(o,c)):o,ut=oe(`cp ${rt}`);function gt(mt){function bt(se){J?.(),O||Pe(o,c,se,v,M,H),T?.(),yt(ut)}Ee(mt,rt,bt,()=>{F?.(),yt(ut)})||bt(mt)}dt(ut),typeof p=="string"?Ue(p).then(gt,F):gt(p)},dr=o=>{var c={r:0,"r+":2,w:577,"w+":578,a:1089,"a+":1090},p=c[o];if(typeof p>"u")throw new Error(`Unknown file open mode: ${o}`);return p},rn=(o,c)=>{var p=0;return o&&(p|=365),c&&(p|=146),p},Vr=o=>Zn(Ad(o)),Oe={EPERM:63,ENOENT:44,ESRCH:71,EINTR:27,EIO:29,ENXIO:60,E2BIG:1,ENOEXEC:45,EBADF:8,ECHILD:12,EAGAIN:6,EWOULDBLOCK:6,ENOMEM:48,EACCES:2,EFAULT:21,ENOTBLK:105,EBUSY:10,EEXIST:20,EXDEV:75,ENODEV:43,ENOTDIR:54,EISDIR:31,EINVAL:28,ENFILE:41,EMFILE:33,ENOTTY:59,ETXTBSY:74,EFBIG:22,ENOSPC:51,ESPIPE:70,EROFS:69,EMLINK:34,EPIPE:64,EDOM:18,ERANGE:68,ENOMSG:49,EIDRM:24,ECHRNG:106,EL2NSYNC:156,EL3HLT:107,EL3RST:108,ELNRNG:109,EUNATCH:110,ENOCSI:111,EL2HLT:112,EDEADLK:16,ENOLCK:46,EBADE:113,EBADR:114,EXFULL:115,ENOANO:104,EBADRQC:103,EBADSLT:102,EDEADLOCK:16,EBFONT:101,ENOSTR:100,ENODATA:116,ETIME:117,ENOSR:118,ENONET:119,ENOPKG:120,EREMOTE:121,ENOLINK:47,EADV:122,ESRMNT:123,ECOMM:124,EPROTO:65,EMULTIHOP:36,EDOTDOT:125,EBADMSG:9,ENOTUNIQ:126,EBADFD:127,EREMCHG:128,ELIBACC:129,ELIBBAD:130,ELIBSCN:131,ELIBMAX:132,ELIBEXEC:133,ENOSYS:52,ENOTEMPTY:55,ENAMETOOLONG:37,ELOOP:32,EOPNOTSUPP:138,EPFNOSUPPORT:139,ECONNRESET:15,ENOBUFS:42,EAFNOSUPPORT:5,EPROTOTYPE:67,ENOTSOCK:57,ENOPROTOOPT:50,ESHUTDOWN:140,ECONNREFUSED:14,EADDRINUSE:3,ECONNABORTED:13,ENETUNREACH:40,ENETDOWN:38,ETIMEDOUT:73,EHOSTDOWN:142,EHOSTUNREACH:23,EINPROGRESS:26,EALREADY:7,EDESTADDRREQ:17,EMSGSIZE:35,EPROTONOSUPPORT:66,ESOCKTNOSUPPORT:137,EADDRNOTAVAIL:4,ENETRESET:39,EISCONN:30,ENOTCONN:53,ETOOMANYREFS:141,EUSERS:136,EDQUOT:19,ESTALE:72,ENOTSUP:138,ENOMEDIUM:148,EILSEQ:25,EOVERFLOW:61,ECANCELED:11,ENOTRECOVERABLE:56,EOWNERDEAD:62,ESTRPIPE:135},D={root:null,mounts:[],devices:{},streams:[],nextInode:1,nameTable:null,currentPath:"/",initialized:!1,ignorePermissions:!0,filesystems:null,syncFSRequests:0,readFiles:{},ErrnoError:class extends Error{name="ErrnoError";constructor(o){super(Vt?Vr(o):""),this.errno=o;for(var c in Oe)if(Oe[c]===o){this.code=c;break}}},FSStream:class{shared={};get object(){return this.node}set object(o){this.node=o}get isRead(){return(this.flags&2097155)!==1}get isWrite(){return(this.flags&2097155)!==0}get isAppend(){return this.flags&1024}get flags(){return this.shared.flags}set flags(o){this.shared.flags=o}get position(){return this.shared.position}set position(o){this.shared.position=o}},FSNode:class{node_ops={};stream_ops={};readMode=365;writeMode=146;mounted=null;constructor(o,c,p,v){o||(o=this),this.parent=o,this.mount=o.mount,this.id=D.nextInode++,this.name=c,this.mode=p,this.rdev=v,this.atime=this.mtime=this.ctime=Date.now()}get read(){return(this.mode&this.readMode)===this.readMode}set read(o){o?this.mode|=this.readMode:this.mode&=~this.readMode}get write(){return(this.mode&this.writeMode)===this.writeMode}set write(o){o?this.mode|=this.writeMode:this.mode&=~this.writeMode}get isFolder(){return D.isDir(this.mode)}get isDevice(){return D.isChrdev(this.mode)}},lookupPath(o,c={}){if(!o)throw new D.ErrnoError(44);c.follow_mount??=!0,it.isAbs(o)||(o=D.cwd()+"/"+o);t:for(var p=0;p<40;p++){for(var v=o.split("/").filter(J=>!!J),M=D.root,T="/",F=0;F<v.length;F++){var O=F===v.length-1;if(O&&c.parent)break;if(v[F]!=="."){if(v[F]===".."){if(T=it.dirname(T),D.isRoot(M)){o=T+"/"+v.slice(F+1).join("/");continue t}else M=M.parent;continue}T=it.join2(T,v[F]);try{M=D.lookupNode(M,v[F])}catch(J){if(J?.errno===44&&O&&c.noent_okay)return{path:T};throw J}if(D.isMountpoint(M)&&(!O||c.follow_mount)&&(M=M.mounted.root),D.isLink(M.mode)&&(!O||c.follow)){if(!M.node_ops.readlink)throw new D.ErrnoError(52);var H=M.node_ops.readlink(M);it.isAbs(H)||(H=it.dirname(T)+"/"+H),o=H+"/"+v.slice(F+1).join("/");continue t}}}return{path:T,node:M}}throw new D.ErrnoError(32)},getPath(o){for(var c;;){if(D.isRoot(o)){var p=o.mount.mountpoint;return c?p[p.length-1]!=="/"?`${p}/${c}`:p+c:p}c=c?`${o.name}/${c}`:o.name,o=o.parent}},hashName(o,c){for(var p=0,v=0;v<c.length;v++)p=(p<<5)-p+c.charCodeAt(v)|0;return(o+p>>>0)%D.nameTable.length},hashAddNode(o){var c=D.hashName(o.parent.id,o.name);o.name_next=D.nameTable[c],D.nameTable[c]=o},hashRemoveNode(o){var c=D.hashName(o.parent.id,o.name);if(D.nameTable[c]===o)D.nameTable[c]=o.name_next;else for(var p=D.nameTable[c];p;){if(p.name_next===o){p.name_next=o.name_next;break}p=p.name_next}},lookupNode(o,c){var p=D.mayLookup(o);if(p)throw new D.ErrnoError(p);for(var v=D.hashName(o.id,c),M=D.nameTable[v];M;M=M.name_next){var T=M.name;if(M.parent.id===o.id&&T===c)return M}return D.lookup(o,c)},createNode(o,c,p,v){I(typeof o=="object");var M=new D.FSNode(o,c,p,v);return D.hashAddNode(M),M},destroyNode(o){D.hashRemoveNode(o)},isRoot(o){return o===o.parent},isMountpoint(o){return!!o.mounted},isFile(o){return(o&61440)===32768},isDir(o){return(o&61440)===16384},isLink(o){return(o&61440)===40960},isChrdev(o){return(o&61440)===8192},isBlkdev(o){return(o&61440)===24576},isFIFO(o){return(o&61440)===4096},isSocket(o){return(o&49152)===49152},flagsToPermissionString(o){var c=["r","w","rw"][o&3];return o&512&&(c+="w"),c},nodePermissions(o,c){return D.ignorePermissions?0:c.includes("r")&&!(o.mode&292)||c.includes("w")&&!(o.mode&146)||c.includes("x")&&!(o.mode&73)?2:0},mayLookup(o){if(!D.isDir(o.mode))return 54;var c=D.nodePermissions(o,"x");return c||(o.node_ops.lookup?0:2)},mayCreate(o,c){if(!D.isDir(o.mode))return 54;try{var p=D.lookupNode(o,c);return 20}catch{}return D.nodePermissions(o,"wx")},mayDelete(o,c,p){var v;try{v=D.lookupNode(o,c)}catch(T){return T.errno}var M=D.nodePermissions(o,"wx");if(M)return M;if(p){if(!D.isDir(v.mode))return 54;if(D.isRoot(v)||D.getPath(v)===D.cwd())return 10}else if(D.isDir(v.mode))return 31;return 0},mayOpen(o,c){return o?D.isLink(o.mode)?32:D.isDir(o.mode)&&(D.flagsToPermissionString(c)!=="r"||c&576)?31:D.nodePermissions(o,D.flagsToPermissionString(c)):44},checkOpExists(o,c){if(!o)throw new D.ErrnoError(c);return o},MAX_OPEN_FDS:4096,nextfd(){for(var o=0;o<=D.MAX_OPEN_FDS;o++)if(!D.streams[o])return o;throw new D.ErrnoError(33)},getStreamChecked(o){var c=D.getStream(o);if(!c)throw new D.ErrnoError(8);return c},getStream:o=>D.streams[o],createStream(o,c=-1){return I(c>=-1),o=Object.assign(new D.FSStream,o),c==-1&&(c=D.nextfd()),o.fd=c,D.streams[c]=o,o},closeStream(o){D.streams[o]=null},dupStream(o,c=-1){var p=D.createStream(o,c);return p.stream_ops?.dup?.(p),p},doSetAttr(o,c,p){var v=o?.stream_ops.setattr,M=v?o:c;v??=c.node_ops.setattr,D.checkOpExists(v,63),v(M,p)},chrdev_stream_ops:{open(o){var c=D.getDevice(o.node.rdev);o.stream_ops=c.stream_ops,o.stream_ops.open?.(o)},llseek(){throw new D.ErrnoError(70)}},major:o=>o>>8,minor:o=>o&255,makedev:(o,c)=>o<<8|c,registerDevice(o,c){D.devices[o]={stream_ops:c}},getDevice:o=>D.devices[o],getMounts(o){for(var c=[],p=[o];p.length;){var v=p.pop();c.push(v),p.push(...v.mounts)}return c},syncfs(o,c){typeof o=="function"&&(c=o,o=!1),D.syncFSRequests++,D.syncFSRequests>1&&S(`warning: ${D.syncFSRequests} FS.syncfs operations in flight at once, probably just doing extra work`);var p=D.getMounts(D.root.mount),v=0;function M(F){return I(D.syncFSRequests>0),D.syncFSRequests--,c(F)}function T(F){if(F)return T.errored?void 0:(T.errored=!0,M(F));++v>=p.length&&M(null)}p.forEach(F=>{if(!F.type.syncfs)return T(null);F.type.syncfs(F,o,T)})},mount(o,c,p){if(typeof o=="string")throw o;var v=p==="/",M=!p,T;if(v&&D.root)throw new D.ErrnoError(10);if(!v&&!M){var F=D.lookupPath(p,{follow_mount:!1});if(p=F.path,T=F.node,D.isMountpoint(T))throw new D.ErrnoError(10);if(!D.isDir(T.mode))throw new D.ErrnoError(54)}var O={type:o,opts:c,mountpoint:p,mounts:[]},H=o.mount(O);return H.mount=O,O.root=H,v?D.root=H:T&&(T.mounted=O,T.mount&&T.mount.mounts.push(O)),H},unmount(o){var c=D.lookupPath(o,{follow_mount:!1});if(!D.isMountpoint(c.node))throw new D.ErrnoError(28);var p=c.node,v=p.mounted,M=D.getMounts(v);Object.keys(D.nameTable).forEach(F=>{for(var O=D.nameTable[F];O;){var H=O.name_next;M.includes(O.mount)&&D.destroyNode(O),O=H}}),p.mounted=null;var T=p.mount.mounts.indexOf(v);I(T!==-1),p.mount.mounts.splice(T,1)},lookup(o,c){return o.node_ops.lookup(o,c)},mknod(o,c,p){var v=D.lookupPath(o,{parent:!0}),M=v.node,T=it.basename(o);if(!T)throw new D.ErrnoError(28);if(T==="."||T==="..")throw new D.ErrnoError(20);var F=D.mayCreate(M,T);if(F)throw new D.ErrnoError(F);if(!M.node_ops.mknod)throw new D.ErrnoError(63);return M.node_ops.mknod(M,T,c,p)},statfs(o){return D.statfsNode(D.lookupPath(o,{follow:!0}).node)},statfsStream(o){return D.statfsNode(o.node)},statfsNode(o){var c={bsize:4096,frsize:4096,blocks:1e6,bfree:5e5,bavail:5e5,files:D.nextInode,ffree:D.nextInode-1,fsid:42,flags:2,namelen:255};return o.node_ops.statfs&&Object.assign(c,o.node_ops.statfs(o.mount.opts.root)),c},create(o,c=438){return c&=4095,c|=32768,D.mknod(o,c,0)},mkdir(o,c=511){return c&=1023,c|=16384,D.mknod(o,c,0)},mkdirTree(o,c){var p=o.split("/"),v="";for(var M of p)if(M){(v||it.isAbs(o))&&(v+="/"),v+=M;try{D.mkdir(v,c)}catch(T){if(T.errno!=20)throw T}}},mkdev(o,c,p){return typeof p>"u"&&(p=c,c=438),c|=8192,D.mknod(o,c,p)},symlink(o,c){if(!Ut.resolve(o))throw new D.ErrnoError(44);var p=D.lookupPath(c,{parent:!0}),v=p.node;if(!v)throw new D.ErrnoError(44);var M=it.basename(c),T=D.mayCreate(v,M);if(T)throw new D.ErrnoError(T);if(!v.node_ops.symlink)throw new D.ErrnoError(63);return v.node_ops.symlink(v,M,o)},rename(o,c){var p=it.dirname(o),v=it.dirname(c),M=it.basename(o),T=it.basename(c),F,O,H;if(F=D.lookupPath(o,{parent:!0}),O=F.node,F=D.lookupPath(c,{parent:!0}),H=F.node,!O||!H)throw new D.ErrnoError(44);if(O.mount!==H.mount)throw new D.ErrnoError(75);var J=D.lookupNode(O,M),rt=Ut.relative(o,v);if(rt.charAt(0)!==".")throw new D.ErrnoError(28);if(rt=Ut.relative(c,p),rt.charAt(0)!==".")throw new D.ErrnoError(55);var ut;try{ut=D.lookupNode(H,T)}catch{}if(J!==ut){var gt=D.isDir(J.mode),mt=D.mayDelete(O,M,gt);if(mt)throw new D.ErrnoError(mt);if(mt=ut?D.mayDelete(H,T,gt):D.mayCreate(H,T),mt)throw new D.ErrnoError(mt);if(!O.node_ops.rename)throw new D.ErrnoError(63);if(D.isMountpoint(J)||ut&&D.isMountpoint(ut))throw new D.ErrnoError(10);if(H!==O&&(mt=D.nodePermissions(O,"w"),mt))throw new D.ErrnoError(mt);D.hashRemoveNode(J);try{O.node_ops.rename(J,H,T),J.parent=H}catch(bt){throw bt}finally{D.hashAddNode(J)}}},rmdir(o){var c=D.lookupPath(o,{parent:!0}),p=c.node,v=it.basename(o),M=D.lookupNode(p,v),T=D.mayDelete(p,v,!0);if(T)throw new D.ErrnoError(T);if(!p.node_ops.rmdir)throw new D.ErrnoError(63);if(D.isMountpoint(M))throw new D.ErrnoError(10);p.node_ops.rmdir(p,v),D.destroyNode(M)},readdir(o){var c=D.lookupPath(o,{follow:!0}),p=c.node,v=D.checkOpExists(p.node_ops.readdir,54);return v(p)},unlink(o){var c=D.lookupPath(o,{parent:!0}),p=c.node;if(!p)throw new D.ErrnoError(44);var v=it.basename(o),M=D.lookupNode(p,v),T=D.mayDelete(p,v,!1);if(T)throw new D.ErrnoError(T);if(!p.node_ops.unlink)throw new D.ErrnoError(63);if(D.isMountpoint(M))throw new D.ErrnoError(10);p.node_ops.unlink(p,v),D.destroyNode(M)},readlink(o){var c=D.lookupPath(o),p=c.node;if(!p)throw new D.ErrnoError(44);if(!p.node_ops.readlink)throw new D.ErrnoError(28);return p.node_ops.readlink(p)},stat(o,c){var p=D.lookupPath(o,{follow:!c}),v=p.node,M=D.checkOpExists(v.node_ops.getattr,63);return M(v)},fstat(o){var c=D.getStreamChecked(o),p=c.node,v=c.stream_ops.getattr,M=v?c:p;return v??=p.node_ops.getattr,D.checkOpExists(v,63),v(M)},lstat(o){return D.stat(o,!0)},doChmod(o,c,p,v){D.doSetAttr(o,c,{mode:p&4095|c.mode&-4096,ctime:Date.now(),dontFollow:v})},chmod(o,c,p){var v;if(typeof o=="string"){var M=D.lookupPath(o,{follow:!p});v=M.node}else v=o;D.doChmod(null,v,c,p)},lchmod(o,c){D.chmod(o,c,!0)},fchmod(o,c){var p=D.getStreamChecked(o);D.doChmod(p,p.node,c,!1)},doChown(o,c,p){D.doSetAttr(o,c,{timestamp:Date.now(),dontFollow:p})},chown(o,c,p,v){var M;if(typeof o=="string"){var T=D.lookupPath(o,{follow:!v});M=T.node}else M=o;D.doChown(null,M,v)},lchown(o,c,p){D.chown(o,c,p,!0)},fchown(o,c,p){var v=D.getStreamChecked(o);D.doChown(v,v.node,!1)},doTruncate(o,c,p){if(D.isDir(c.mode))throw new D.ErrnoError(31);if(!D.isFile(c.mode))throw new D.ErrnoError(28);var v=D.nodePermissions(c,"w");if(v)throw new D.ErrnoError(v);D.doSetAttr(o,c,{size:p,timestamp:Date.now()})},truncate(o,c){if(c<0)throw new D.ErrnoError(28);var p;if(typeof o=="string"){var v=D.lookupPath(o,{follow:!0});p=v.node}else p=o;D.doTruncate(null,p,c)},ftruncate(o,c){var p=D.getStreamChecked(o);if(c<0||(p.flags&2097155)===0)throw new D.ErrnoError(28);D.doTruncate(p,p.node,c)},utime(o,c,p){var v=D.lookupPath(o,{follow:!0}),M=v.node,T=D.checkOpExists(M.node_ops.setattr,63);T(M,{atime:c,mtime:p})},open(o,c,p=438){if(o==="")throw new D.ErrnoError(44);c=typeof c=="string"?dr(c):c,c&64?p=p&4095|32768:p=0;var v,M;if(typeof o=="object")v=o;else{M=o.endsWith("/");var T=D.lookupPath(o,{follow:!(c&131072),noent_okay:!0});v=T.node,o=T.path}var F=!1;if(c&64)if(v){if(c&128)throw new D.ErrnoError(20)}else{if(M)throw new D.ErrnoError(31);v=D.mknod(o,p|511,0),F=!0}if(!v)throw new D.ErrnoError(44);if(D.isChrdev(v.mode)&&(c&=-513),c&65536&&!D.isDir(v.mode))throw new D.ErrnoError(54);if(!F){var O=D.mayOpen(v,c);if(O)throw new D.ErrnoError(O)}c&512&&!F&&D.truncate(v,0),c&=-131713;var H=D.createStream({node:v,path:D.getPath(v),flags:c,seekable:!0,position:0,stream_ops:v.stream_ops,ungotten:[],error:!1});return H.stream_ops.open&&H.stream_ops.open(H),F&&D.chmod(v,p&511),e.logReadFiles&&!(c&1)&&(o in D.readFiles||(D.readFiles[o]=1)),H},close(o){if(D.isClosed(o))throw new D.ErrnoError(8);o.getdents&&(o.getdents=null);try{o.stream_ops.close&&o.stream_ops.close(o)}catch(c){throw c}finally{D.closeStream(o.fd)}o.fd=null},isClosed(o){return o.fd===null},llseek(o,c,p){if(D.isClosed(o))throw new D.ErrnoError(8);if(!o.seekable||!o.stream_ops.llseek)throw new D.ErrnoError(70);if(p!=0&&p!=1&&p!=2)throw new D.ErrnoError(28);return o.position=o.stream_ops.llseek(o,c,p),o.ungotten=[],o.position},read(o,c,p,v,M){if(I(p>=0),v<0||M<0)throw new D.ErrnoError(28);if(D.isClosed(o))throw new D.ErrnoError(8);if((o.flags&2097155)===1)throw new D.ErrnoError(8);if(D.isDir(o.node.mode))throw new D.ErrnoError(31);if(!o.stream_ops.read)throw new D.ErrnoError(28);var T=typeof M<"u";if(!T)M=o.position;else if(!o.seekable)throw new D.ErrnoError(70);var F=o.stream_ops.read(o,c,p,v,M);return T||(o.position+=F),F},write(o,c,p,v,M,T){if(I(p>=0),v<0||M<0)throw new D.ErrnoError(28);if(D.isClosed(o))throw new D.ErrnoError(8);if((o.flags&2097155)===0)throw new D.ErrnoError(8);if(D.isDir(o.node.mode))throw new D.ErrnoError(31);if(!o.stream_ops.write)throw new D.ErrnoError(28);o.seekable&&o.flags&1024&&D.llseek(o,0,2);var F=typeof M<"u";if(!F)M=o.position;else if(!o.seekable)throw new D.ErrnoError(70);var O=o.stream_ops.write(o,c,p,v,M,T);return F||(o.position+=O),O},mmap(o,c,p,v,M){if((v&2)!==0&&(M&2)===0&&(o.flags&2097155)!==2)throw new D.ErrnoError(2);if((o.flags&2097155)===1)throw new D.ErrnoError(2);if(!o.stream_ops.mmap)throw new D.ErrnoError(43);if(!c)throw new D.ErrnoError(28);return o.stream_ops.mmap(o,c,p,v,M)},msync(o,c,p,v,M){return I(p>=0),o.stream_ops.msync?o.stream_ops.msync(o,c,p,v,M):0},ioctl(o,c,p){if(!o.stream_ops.ioctl)throw new D.ErrnoError(59);return o.stream_ops.ioctl(o,c,p)},readFile(o,c={}){if(c.flags=c.flags||0,c.encoding=c.encoding||"binary",c.encoding!=="utf8"&&c.encoding!=="binary")throw new Error(`Invalid encoding type "${c.encoding}"`);var p=D.open(o,c.flags),v=D.stat(o),M=v.size,T=new Uint8Array(M);return D.read(p,T,0,M,0),c.encoding==="utf8"&&(T=nn(T)),D.close(p),T},writeFile(o,c,p={}){p.flags=p.flags||577;var v=D.open(o,p.flags,p.mode);if(typeof c=="string"&&(c=new Uint8Array(ce(c,!0))),ArrayBuffer.isView(c))D.write(v,c,0,c.byteLength,void 0,p.canOwn);else throw new Error("Unsupported data type");D.close(v)},cwd:()=>D.currentPath,chdir(o){var c=D.lookupPath(o,{follow:!0});if(c.node===null)throw new D.ErrnoError(44);if(!D.isDir(c.node.mode))throw new D.ErrnoError(54);var p=D.nodePermissions(c.node,"x");if(p)throw new D.ErrnoError(p);D.currentPath=c.path},createDefaultDirectories(){D.mkdir("/tmp"),D.mkdir("/home"),D.mkdir("/home/web_user")},createDefaultDevices(){D.mkdir("/dev"),D.registerDevice(D.makedev(1,3),{read:()=>0,write:(v,M,T,F,O)=>F,llseek:()=>0}),D.mkdev("/dev/null",D.makedev(1,3)),de.register(D.makedev(5,0),de.default_tty_ops),de.register(D.makedev(6,0),de.default_tty1_ops),D.mkdev("/dev/tty",D.makedev(5,0)),D.mkdev("/dev/tty1",D.makedev(6,0));var o=new Uint8Array(1024),c=0,p=()=>(c===0&&(Tt(o),c=o.byteLength),o[--c]);D.createDevice("/dev","random",p),D.createDevice("/dev","urandom",p),D.mkdir("/dev/shm"),D.mkdir("/dev/shm/tmp")},createSpecialDirectories(){D.mkdir("/proc");var o=D.mkdir("/proc/self");D.mkdir("/proc/self/fd"),D.mount({mount(){var c=D.createNode(o,"fd",16895,73);return c.stream_ops={llseek:Yt.stream_ops.llseek},c.node_ops={lookup(p,v){var M=+v,T=D.getStreamChecked(M),F={parent:null,mount:{mountpoint:"fake"},node_ops:{readlink:()=>T.path},id:M+1};return F.parent=F,F},readdir(){return Array.from(D.streams.entries()).filter(([p,v])=>v).map(([p,v])=>p.toString())}},c}},{},"/proc/self/fd")},createStandardStreams(o,c,p){o?D.createDevice("/dev","stdin",o):D.symlink("/dev/tty","/dev/stdin"),c?D.createDevice("/dev","stdout",null,c):D.symlink("/dev/tty","/dev/stdout"),p?D.createDevice("/dev","stderr",null,p):D.symlink("/dev/tty1","/dev/stderr");var v=D.open("/dev/stdin",0),M=D.open("/dev/stdout",1),T=D.open("/dev/stderr",1);I(v.fd===0,`invalid handle for stdin (${v.fd})`),I(M.fd===1,`invalid handle for stdout (${M.fd})`),I(T.fd===2,`invalid handle for stderr (${T.fd})`)},staticInit(){D.nameTable=new Array(4096),D.mount(Yt,{},"/"),D.createDefaultDirectories(),D.createDefaultDevices(),D.createSpecialDirectories(),D.filesystems={MEMFS:Yt}},init(o,c,p){I(!D.initialized,"FS.init was previously called. If you want to initialize later with custom parameters, remove any earlier calls (note that one is automatically added to the generated code)"),D.initialized=!0,o??=e.stdin,c??=e.stdout,p??=e.stderr,D.createStandardStreams(o,c,p)},quit(){D.initialized=!1,Bh(0);for(var o of D.streams)o&&D.close(o)},findObject(o,c){var p=D.analyzePath(o,c);return p.exists?p.object:null},analyzePath(o,c){try{var p=D.lookupPath(o,{follow:!c});o=p.path}catch{}var v={isRoot:!1,exists:!1,error:0,name:null,path:null,object:null,parentExists:!1,parentPath:null,parentObject:null};try{var p=D.lookupPath(o,{parent:!0});v.parentExists=!0,v.parentPath=p.path,v.parentObject=p.node,v.name=it.basename(o),p=D.lookupPath(o,{follow:!c}),v.exists=!0,v.path=p.path,v.object=p.node,v.name=p.node.name,v.isRoot=p.path==="/"}catch(M){v.error=M.errno}return v},createPath(o,c,p,v){o=typeof o=="string"?o:D.getPath(o);for(var M=c.split("/").reverse();M.length;){var T=M.pop();if(T){var F=it.join2(o,T);try{D.mkdir(F)}catch(O){if(O.errno!=20)throw O}o=F}}return F},createFile(o,c,p,v,M){var T=it.join2(typeof o=="string"?o:D.getPath(o),c),F=rn(v,M);return D.create(T,F)},createDataFile(o,c,p,v,M,T){var F=c;o&&(o=typeof o=="string"?o:D.getPath(o),F=c?it.join2(o,c):o);var O=rn(v,M),H=D.create(F,O);if(p){if(typeof p=="string"){for(var J=new Array(p.length),rt=0,ut=p.length;rt<ut;++rt)J[rt]=p.charCodeAt(rt);p=J}D.chmod(H,O|146);var gt=D.open(H,577);D.write(gt,p,0,p.length,0,T),D.close(gt),D.chmod(H,O)}},createDevice(o,c,p,v){var M=it.join2(typeof o=="string"?o:D.getPath(o),c),T=rn(!!p,!!v);D.createDevice.major??=64;var F=D.makedev(D.createDevice.major++,0);return D.registerDevice(F,{open(O){O.seekable=!1},close(O){v?.buffer?.length&&v(10)},read(O,H,J,rt,ut){for(var gt=0,mt=0;mt<rt;mt++){var bt;try{bt=p()}catch{throw new D.ErrnoError(29)}if(bt===void 0&&gt===0)throw new D.ErrnoError(6);if(bt==null)break;gt++,H[J+mt]=bt}return gt&&(O.node.atime=Date.now()),gt},write(O,H,J,rt,ut){for(var gt=0;gt<rt;gt++)try{v(H[J+gt])}catch{throw new D.ErrnoError(29)}return rt&&(O.node.mtime=O.node.ctime=Date.now()),gt}}),D.mkdev(M,T,F)},forceLoadFile(o){if(o.isDevice||o.isFolder||o.link||o.contents)return!0;if(typeof XMLHttpRequest<"u")throw new Error("Lazy loading should have been performed (contents set) in createLazyFile, but it was not. Lazy loading only works in web workers. Use --embed-file or --preload-file in emcc on the main thread.");try{o.contents=b(o.url),o.usedBytes=o.contents.length}catch{throw new D.ErrnoError(29)}},createLazyFile(o,c,p,v,M){class T{lengthKnown=!1;chunks=[];get(mt){if(!(mt>this.length-1||mt<0)){var bt=mt%this.chunkSize,se=mt/this.chunkSize|0;return this.getter(se)[bt]}}setDataGetter(mt){this.getter=mt}cacheLength(){var mt=new XMLHttpRequest;if(mt.open("HEAD",p,!1),mt.send(null),!(mt.status>=200&&mt.status<300||mt.status===304))throw new Error("Couldn't load "+p+". Status: "+mt.status);var bt=Number(mt.getResponseHeader("Content-length")),se,Se=(se=mt.getResponseHeader("Accept-Ranges"))&&se==="bytes",xe=(se=mt.getResponseHeader("Content-Encoding"))&&se==="gzip",Ve=1024*1024;Se||(Ve=bt);var Re=(on,kn)=>{if(on>kn)throw new Error("invalid range ("+on+", "+kn+") or no bytes requested!");if(kn>bt-1)throw new Error("only "+bt+" bytes available! programmer error!");var ke=new XMLHttpRequest;if(ke.open("GET",p,!1),bt!==Ve&&ke.setRequestHeader("Range","bytes="+on+"-"+kn),ke.responseType="arraybuffer",ke.overrideMimeType&&ke.overrideMimeType("text/plain; charset=x-user-defined"),ke.send(null),!(ke.status>=200&&ke.status<300||ke.status===304))throw new Error("Couldn't load "+p+". Status: "+ke.status);return ke.response!==void 0?new Uint8Array(ke.response||[]):ce(ke.responseText||"",!0)},In=this;In.setDataGetter(on=>{var kn=on*Ve,ke=(on+1)*Ve-1;if(ke=Math.min(ke,bt-1),typeof In.chunks[on]>"u"&&(In.chunks[on]=Re(kn,ke)),typeof In.chunks[on]>"u")throw new Error("doXHR failed!");return In.chunks[on]}),(xe||!bt)&&(Ve=bt=1,bt=this.getter(0).length,Ve=bt,w("LazyFiles on gzip forces download of the whole file when length is accessed")),this._length=bt,this._chunkSize=Ve,this.lengthKnown=!0}get length(){return this.lengthKnown||this.cacheLength(),this._length}get chunkSize(){return this.lengthKnown||this.cacheLength(),this._chunkSize}}if(typeof XMLHttpRequest<"u"){if(!r)throw"Cannot do synchronous binary XHRs outside webworkers in modern browsers. Use --embed-file or --preload-file in emcc";var F=new T,O={isDevice:!1,contents:F}}else var O={isDevice:!1,url:p};var H=D.createFile(o,c,O,v,M);O.contents?H.contents=O.contents:O.url&&(H.contents=null,H.url=O.url),Object.defineProperties(H,{usedBytes:{get:function(){return this.contents.length}}});var J={},rt=Object.keys(H.stream_ops);rt.forEach(gt=>{var mt=H.stream_ops[gt];J[gt]=(...bt)=>(D.forceLoadFile(H),mt(...bt))});function ut(gt,mt,bt,se,Se){var xe=gt.node.contents;if(Se>=xe.length)return 0;var Ve=Math.min(xe.length-Se,se);if(I(Ve>=0),xe.slice)for(var Re=0;Re<Ve;Re++)mt[bt+Re]=xe[Se+Re];else for(var Re=0;Re<Ve;Re++)mt[bt+Re]=xe.get(Se+Re);return Ve}return J.read=(gt,mt,bt,se,Se)=>(D.forceLoadFile(H),ut(gt,mt,bt,se,Se)),J.mmap=(gt,mt,bt,se,Se)=>{D.forceLoadFile(H);var xe=Ce(mt);if(!xe)throw new D.ErrnoError(48);return ut(gt,ot,xe,mt,bt),{ptr:xe,allocated:!0}},H.stream_ops=J,H},absolutePath(){st("FS.absolutePath has been removed; use PATH_FS.resolve instead")},createFolder(){st("FS.createFolder has been removed; use FS.mkdir instead")},createLink(){st("FS.createLink has been removed; use FS.symlink instead")},joinPath(){st("FS.joinPath has been removed; use PATH.join instead")},mmapAlloc(){st("FS.mmapAlloc has been replaced by the top level function mmapAlloc")},standardizePath(){st("FS.standardizePath has been removed; use PATH.normalize instead")}},be={DEFAULT_POLLMASK:5,calculateAt(o,c,p){if(it.isAbs(c))return c;var v;if(o===-100)v=D.cwd();else{var M=be.getStreamFromFD(o);v=M.path}if(c.length==0){if(!p)throw new D.ErrnoError(44);return v}return v+"/"+c},writeStat(o,c){ft[o>>2]=c.dev,ft[o+4>>2]=c.mode,Pt[o+8>>2]=c.nlink,ft[o+12>>2]=c.uid,ft[o+16>>2]=c.gid,ft[o+20>>2]=c.rdev,Gt[o+24>>3]=BigInt(c.size),ft[o+32>>2]=4096,ft[o+36>>2]=c.blocks;var p=c.atime.getTime(),v=c.mtime.getTime(),M=c.ctime.getTime();return Gt[o+40>>3]=BigInt(Math.floor(p/1e3)),Pt[o+48>>2]=p%1e3*1e3*1e3,Gt[o+56>>3]=BigInt(Math.floor(v/1e3)),Pt[o+64>>2]=v%1e3*1e3*1e3,Gt[o+72>>3]=BigInt(Math.floor(M/1e3)),Pt[o+80>>2]=M%1e3*1e3*1e3,Gt[o+88>>3]=BigInt(c.ino),0},writeStatFs(o,c){ft[o+4>>2]=c.bsize,ft[o+40>>2]=c.bsize,ft[o+8>>2]=c.blocks,ft[o+12>>2]=c.bfree,ft[o+16>>2]=c.bavail,ft[o+20>>2]=c.files,ft[o+24>>2]=c.ffree,ft[o+28>>2]=c.fsid,ft[o+44>>2]=c.flags,ft[o+36>>2]=c.namelen},doMsync(o,c,p,v,M){if(!D.isFile(c.node.mode))throw new D.ErrnoError(43);if(v&2)return 0;var T=xt.slice(o,o+p);D.msync(c,T,M,p,v)},getStreamFromFD(o){var c=D.getStreamChecked(o);return c},varargs:void 0,getStr(o){var c=Zn(o);return c}};function sn(o,c,p){try{var v=be.getStreamFromFD(o);if(I(!p),v.fd===c)return-28;if(c<0||c>=D.MAX_OPEN_FDS)return-8;var M=D.getStream(c);return M&&D.close(M),D.dupStream(v,c).fd}catch(T){if(typeof D>"u"||T.name!=="ErrnoError")throw T;return-T.errno}}var We=()=>{I(be.varargs!=null);var o=ft[+be.varargs>>2];return be.varargs+=4,o},Pi=We;function Ji(o,c,p){be.varargs=p;try{var v=be.getStreamFromFD(o);switch(c){case 0:{var M=We();if(M<0)return-28;for(;D.streams[M];)M++;var T;return T=D.dupStream(v,M),T.fd}case 1:case 2:return 0;case 3:return v.flags;case 4:{var M=We();return v.flags|=M,0}case 12:{var M=Pi(),F=0;return It[M+F>>1]=2,0}case 13:case 14:return 0}return-28}catch(O){if(typeof D>"u"||O.name!=="ErrnoError")throw O;return-O.errno}}function n0(o,c){try{return be.writeStat(c,D.fstat(o))}catch(p){if(typeof D>"u"||p.name!=="ErrnoError")throw p;return-p.errno}}function i0(o,c,p){be.varargs=p;try{var v=be.getStreamFromFD(o);switch(c){case 21509:return v.tty?0:-59;case 21505:{if(!v.tty)return-59;if(v.tty.ops.ioctl_tcgets){var M=v.tty.ops.ioctl_tcgets(v),T=Pi();ft[T>>2]=M.c_iflag||0,ft[T+4>>2]=M.c_oflag||0,ft[T+8>>2]=M.c_cflag||0,ft[T+12>>2]=M.c_lflag||0;for(var F=0;F<32;F++)ot[T+F+17]=M.c_cc[F]||0;return 0}return 0}case 21510:case 21511:case 21512:return v.tty?0:-59;case 21506:case 21507:case 21508:{if(!v.tty)return-59;if(v.tty.ops.ioctl_tcsets){for(var T=Pi(),O=ft[T>>2],H=ft[T+4>>2],J=ft[T+8>>2],rt=ft[T+12>>2],ut=[],F=0;F<32;F++)ut.push(ot[T+F+17]);return v.tty.ops.ioctl_tcsets(v.tty,c,{c_iflag:O,c_oflag:H,c_cflag:J,c_lflag:rt,c_cc:ut})}return 0}case 21519:{if(!v.tty)return-59;var T=Pi();return ft[T>>2]=0,0}case 21520:return v.tty?-28:-59;case 21531:{var T=Pi();return D.ioctl(v,c,T)}case 21523:{if(!v.tty)return-59;if(v.tty.ops.ioctl_tiocgwinsz){var gt=v.tty.ops.ioctl_tiocgwinsz(v.tty),T=Pi();It[T>>1]=gt[0],It[T+2>>1]=gt[1]}return 0}case 21524:return v.tty?0:-59;case 21515:return v.tty?0:-59;default:return-28}}catch(mt){if(typeof D>"u"||mt.name!=="ErrnoError")throw mt;return-mt.errno}}function r0(o,c){try{return o=be.getStr(o),be.writeStat(c,D.lstat(o))}catch(p){if(typeof D>"u"||p.name!=="ErrnoError")throw p;return-p.errno}}function s0(o,c,p,v){try{c=be.getStr(c);var M=v&256,T=v&4096;return v=v&-6401,I(!v,`unknown flags in __syscall_newfstatat: ${v}`),c=be.calculateAt(o,c,T),be.writeStat(p,M?D.lstat(c):D.stat(c))}catch(F){if(typeof D>"u"||F.name!=="ErrnoError")throw F;return-F.errno}}function o0(o,c,p,v){be.varargs=v;try{c=be.getStr(c),c=be.calculateAt(o,c);var M=v?We():0;return D.open(c,p,M).fd}catch(T){if(typeof D>"u"||T.name!=="ErrnoError")throw T;return-T.errno}}function a0(o,c){try{return o=be.getStr(o),be.writeStat(c,D.stat(o))}catch(p){if(typeof D>"u"||p.name!=="ErrnoError")throw p;return-p.errno}}var c0=()=>st("native code called abort()"),Xe=o=>{for(var c="";;){var p=xt[o++];if(!p)return c;c+=String.fromCharCode(p)}},bs={},Hr={},Oa={},yo=class extends Error{constructor(c){super(c),this.name="BindingError"}},Me=o=>{throw new yo(o)};function l0(o,c,p={}){var v=c.name;if(o||Me(`type "${v}" must have a positive integer typeid pointer`),Hr.hasOwnProperty(o)){if(p.ignoreDuplicateRegistrations)return;Me(`Cannot register type '${v}' twice`)}if(Hr[o]=c,delete Oa[o],bs.hasOwnProperty(o)){var M=bs[o];delete bs[o],M.forEach(T=>T())}}function Kn(o,c,p={}){if(c.argPackAdvance===void 0)throw new TypeError("registerType registeredInstance requires argPackAdvance");return l0(o,c,p)}var Kf=(o,c,p)=>{switch(c){case 1:return p?v=>ot[v]:v=>xt[v];case 2:return p?v=>It[v>>1]:v=>At[v>>1];case 4:return p?v=>ft[v>>2]:v=>Pt[v>>2];case 8:return p?v=>Gt[v>>3]:v=>Zt[v>>3];default:throw new TypeError(`invalid integer width (${c}): ${o}`)}},Gr=o=>{if(o===null)return"null";var c=typeof o;return c==="object"||c==="array"||c==="function"?o.toString():""+o},Qf=(o,c,p,v)=>{if(c<p||c>v)throw new TypeError(`Passing a number "${Gr(c)}" from JS side to C/C++ side to an argument of type "${o}", which is outside the valid range [${p}, ${v}]!`)},h0=(o,c,p,v,M)=>{c=Xe(c);let T=v===0n,F=O=>O;if(T){let O=p*8;F=H=>BigInt.asUintN(O,H),M=F(M)}Kn(o,{name:c,fromWireType:F,toWireType:(O,H)=>{if(typeof H=="number")H=BigInt(H);else if(typeof H!="bigint")throw new TypeError(`Cannot convert "${Gr(H)}" to ${this.name}`);return Qf(c,H,v,M),H},argPackAdvance:Ii,readValueFromPointer:Kf(c,p,!T),destructorFunction:null})},Ii=8,u0=(o,c,p,v)=>{c=Xe(c),Kn(o,{name:c,fromWireType:function(M){return!!M},toWireType:function(M,T){return T?p:v},argPackAdvance:Ii,readValueFromPointer:function(M){return this.fromWireType(xt[M])},destructorFunction:null})},f0=o=>({count:o.count,deleteScheduled:o.deleteScheduled,preservePointerOnDelete:o.preservePointerOnDelete,ptr:o.ptr,ptrType:o.ptrType,smartPtr:o.smartPtr,smartPtrType:o.smartPtrType}),Ch=o=>{function c(p){return p.$$.ptrType.registeredClass.name}Me(c(o)+" instance already deleted")},Rh=!1,td=o=>{},d0=o=>{o.smartPtr?o.smartPtrType.rawDestructor(o.smartPtr):o.ptrType.registeredClass.rawDestructor(o.ptr)},ed=o=>{o.count.value-=1;var c=o.count.value===0;c&&d0(o)},nd=(o,c,p)=>{if(c===p)return o;if(p.baseClass===void 0)return null;var v=nd(o,c,p.baseClass);return v===null?null:p.downcast(v)},id={},p0={},m0=(o,c)=>{for(c===void 0&&Me("ptr should not be undefined");o.baseClass;)c=o.upcast(c),o=o.baseClass;return c},g0=(o,c)=>(c=m0(o,c),p0[c]),_0=class extends Error{constructor(c){super(c),this.name="InternalError"}},ka=o=>{throw new _0(o)},Ba=(o,c)=>{(!c.ptrType||!c.ptr)&&ka("makeClassHandle requires ptr and ptrType");var p=!!c.smartPtrType,v=!!c.smartPtr;return p!==v&&ka("Both smartPtrType and smartPtr must be specified"),c.count={value:1},xo(Object.create(o,{$$:{value:c,writable:!0}}))};function rd(o){var c=this.getPointee(o);if(!c)return this.destructor(o),null;var p=g0(this.registeredClass,c);if(p!==void 0){if(p.$$.count.value===0)return p.$$.ptr=c,p.$$.smartPtr=o,p.clone();var v=p.clone();return this.destructor(o),v}function M(){return this.isSmartPointer?Ba(this.registeredClass.instancePrototype,{ptrType:this.pointeeType,ptr:c,smartPtrType:this,smartPtr:o}):Ba(this.registeredClass.instancePrototype,{ptrType:this,ptr:o})}var T=this.registeredClass.getActualType(c),F=id[T];if(!F)return M.call(this);var O;this.isConst?O=F.constPointerType:O=F.pointerType;var H=nd(c,this.registeredClass,O.registeredClass);return H===null?M.call(this):this.isSmartPointer?Ba(O.registeredClass.instancePrototype,{ptrType:O,ptr:H,smartPtrType:this,smartPtr:o}):Ba(O.registeredClass.instancePrototype,{ptrType:O,ptr:H})}var xo=o=>typeof FinalizationRegistry>"u"?(xo=c=>c,o):(Rh=new FinalizationRegistry(c=>{console.warn(c.leakWarning),ed(c.$$)}),xo=c=>{var p=c.$$,v=!!p.smartPtr;if(v){var M={$$:p},T=p.ptrType.registeredClass,F=new Error(`Embind found a leaked C++ instance ${T.name} <${Wt(p.ptr)}>.
We'll free it automatically in this case, but this functionality is not reliable across various environments.
Make sure to invoke .delete() manually once you're done with the instance instead.
Originally allocated`);"captureStackTrace"in Error&&Error.captureStackTrace(F,rd),M.leakWarning=F.stack.replace(/^Error: /,""),Rh.register(c,M,c)}return c},td=c=>Rh.unregister(c),xo(o)),za=[],v0=()=>{for(;za.length;){var o=za.pop();o.$$.deleteScheduled=!1,o.delete()}},sd,y0=()=>{let o=Va.prototype;Object.assign(o,{isAliasOf(p){if(!(this instanceof Va)||!(p instanceof Va))return!1;var v=this.$$.ptrType.registeredClass,M=this.$$.ptr;p.$$=p.$$;for(var T=p.$$.ptrType.registeredClass,F=p.$$.ptr;v.baseClass;)M=v.upcast(M),v=v.baseClass;for(;T.baseClass;)F=T.upcast(F),T=T.baseClass;return v===T&&M===F},clone(){if(this.$$.ptr||Ch(this),this.$$.preservePointerOnDelete)return this.$$.count.value+=1,this;var p=xo(Object.create(Object.getPrototypeOf(this),{$$:{value:f0(this.$$)}}));return p.$$.count.value+=1,p.$$.deleteScheduled=!1,p},delete(){this.$$.ptr||Ch(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&Me("Object already scheduled for deletion"),td(this),ed(this.$$),this.$$.preservePointerOnDelete||(this.$$.smartPtr=void 0,this.$$.ptr=void 0)},isDeleted(){return!this.$$.ptr},deleteLater(){return this.$$.ptr||Ch(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&Me("Object already scheduled for deletion"),za.push(this),za.length===1&&sd&&sd(v0),this.$$.deleteScheduled=!0,this}});let c=Symbol.dispose;c&&(o[c]=o.delete)};function Va(){}var Ha=(o,c)=>Object.defineProperty(c,"name",{value:o}),Ph=(o,c,p)=>{if(o[c].overloadTable===void 0){var v=o[c];o[c]=function(...M){return o[c].overloadTable.hasOwnProperty(M.length)||Me(`Function '${p}' called with an invalid number of arguments (${M.length}) - expects one of (${o[c].overloadTable})!`),o[c].overloadTable[M.length].apply(this,M)},o[c].overloadTable=[],o[c].overloadTable[v.argCount]=v}},Ih=(o,c,p)=>{e.hasOwnProperty(o)?((p===void 0||e[o].overloadTable!==void 0&&e[o].overloadTable[p]!==void 0)&&Me(`Cannot register public name '${o}' twice`),Ph(e,o,o),e[o].overloadTable.hasOwnProperty(p)&&Me(`Cannot register multiple overloads of a function with the same number of arguments (${p})!`),e[o].overloadTable[p]=c):(e[o]=c,e[o].argCount=p)},x0=48,b0=57,S0=o=>{I(typeof o=="string"),o=o.replace(/[^a-zA-Z0-9_]/g,"$");var c=o.charCodeAt(0);return c>=x0&&c<=b0?`_${o}`:o};function M0(o,c,p,v,M,T,F,O){this.name=o,this.constructor=c,this.instancePrototype=p,this.rawDestructor=v,this.baseClass=M,this.getActualType=T,this.upcast=F,this.downcast=O,this.pureVirtualFunctions=[]}var Ga=(o,c,p)=>{for(;c!==p;)c.upcast||Me(`Expected null or instance of ${p.name}, got an instance of ${c.name}`),o=c.upcast(o),c=c.baseClass;return o};function w0(o,c){if(c===null)return this.isReference&&Me(`null is not a valid ${this.name}`),0;c.$$||Me(`Cannot pass "${Gr(c)}" as a ${this.name}`),c.$$.ptr||Me(`Cannot pass deleted object as a pointer of type ${this.name}`);var p=c.$$.ptrType.registeredClass,v=Ga(c.$$.ptr,p,this.registeredClass);return v}function E0(o,c){var p;if(c===null)return this.isReference&&Me(`null is not a valid ${this.name}`),this.isSmartPointer?(p=this.rawConstructor(),o!==null&&o.push(this.rawDestructor,p),p):0;(!c||!c.$$)&&Me(`Cannot pass "${Gr(c)}" as a ${this.name}`),c.$$.ptr||Me(`Cannot pass deleted object as a pointer of type ${this.name}`),!this.isConst&&c.$$.ptrType.isConst&&Me(`Cannot convert argument of type ${c.$$.smartPtrType?c.$$.smartPtrType.name:c.$$.ptrType.name} to parameter type ${this.name}`);var v=c.$$.ptrType.registeredClass;if(p=Ga(c.$$.ptr,v,this.registeredClass),this.isSmartPointer)switch(c.$$.smartPtr===void 0&&Me("Passing raw pointer to smart pointer is illegal"),this.sharingPolicy){case 0:c.$$.smartPtrType===this?p=c.$$.smartPtr:Me(`Cannot convert argument of type ${c.$$.smartPtrType?c.$$.smartPtrType.name:c.$$.ptrType.name} to parameter type ${this.name}`);break;case 1:p=c.$$.smartPtr;break;case 2:if(c.$$.smartPtrType===this)p=c.$$.smartPtr;else{var M=c.clone();p=this.rawShare(p,He.toHandle(()=>M.delete())),o!==null&&o.push(this.rawDestructor,p)}break;default:Me("Unsupporting sharing policy")}return p}function T0(o,c){if(c===null)return this.isReference&&Me(`null is not a valid ${this.name}`),0;c.$$||Me(`Cannot pass "${Gr(c)}" as a ${this.name}`),c.$$.ptr||Me(`Cannot pass deleted object as a pointer of type ${this.name}`),c.$$.ptrType.isConst&&Me(`Cannot convert argument of type ${c.$$.ptrType.name} to parameter type ${this.name}`);var p=c.$$.ptrType.registeredClass,v=Ga(c.$$.ptr,p,this.registeredClass);return v}function Wa(o){return this.fromWireType(Pt[o>>2])}var A0=()=>{Object.assign(Xa.prototype,{getPointee(o){return this.rawGetPointee&&(o=this.rawGetPointee(o)),o},destructor(o){this.rawDestructor?.(o)},argPackAdvance:Ii,readValueFromPointer:Wa,fromWireType:rd})};function Xa(o,c,p,v,M,T,F,O,H,J,rt){this.name=o,this.registeredClass=c,this.isReference=p,this.isConst=v,this.isSmartPointer=M,this.pointeeType=T,this.sharingPolicy=F,this.rawGetPointee=O,this.rawConstructor=H,this.rawShare=J,this.rawDestructor=rt,!M&&c.baseClass===void 0?v?(this.toWireType=w0,this.destructorFunction=null):(this.toWireType=T0,this.destructorFunction=null):this.toWireType=E0}var od=(o,c,p)=>{e.hasOwnProperty(o)||ka("Replacing nonexistent public symbol"),e[o].overloadTable!==void 0&&p!==void 0?e[o].overloadTable[p]=c:(e[o]=c,e[o].argCount=p)},ad=[],qa,wt=o=>{var c=ad[o];return c||(ad[o]=c=qa.get(o)),I(qa.get(o)==c,"JavaScript-side Wasm function table mirror is out of date!"),c},Di=(o,c,p=!1)=>{I(!p,"Async bindings are only supported with JSPI."),o=Xe(o);function v(){var T=wt(c);return T}var M=v();return typeof M!="function"&&Me(`unknown function pointer with signature ${o}: ${c}`),M};class C0 extends Error{}var cd=o=>{var c=Td(o),p=Xe(c);return hi(c),p},Wr=(o,c)=>{var p=[],v={};function M(T){if(!v[T]&&!Hr[T]){if(Oa[T]){Oa[T].forEach(M);return}p.push(T),v[T]=!0}}throw c.forEach(M),new C0(`${o}: `+p.map(cd).join([", "]))},li=(o,c,p)=>{o.forEach(O=>Oa[O]=c);function v(O){var H=p(O);H.length!==o.length&&ka("Mismatched type converter count");for(var J=0;J<o.length;++J)Kn(o[J],H[J])}var M=new Array(c.length),T=[],F=0;c.forEach((O,H)=>{Hr.hasOwnProperty(O)?M[H]=Hr[O]:(T.push(O),bs.hasOwnProperty(O)||(bs[O]=[]),bs[O].push(()=>{M[H]=Hr[O],++F,F===T.length&&v(M)}))}),T.length===0&&v(M)},R0=(o,c,p,v,M,T,F,O,H,J,rt,ut,gt)=>{rt=Xe(rt),T=Di(M,T),O&&=Di(F,O),J&&=Di(H,J),gt=Di(ut,gt);var mt=S0(rt);Ih(mt,function(){Wr(`Cannot construct ${rt} due to unbound types`,[v])}),li([o,c,p],v?[v]:[],bt=>{bt=bt[0];var se,Se;v?(se=bt.registeredClass,Se=se.instancePrototype):Se=Va.prototype;var xe=Ha(rt,function(...ke){if(Object.getPrototypeOf(this)!==Ve)throw new yo(`Use 'new' to construct ${rt}`);if(Re.constructor_body===void 0)throw new yo(`${rt} has no accessible constructor`);var Mo=Re.constructor_body[ke.length];if(Mo===void 0)throw new yo(`Tried to invoke ctor of ${rt} with invalid number of parameters (${ke.length}) - expected (${Object.keys(Re.constructor_body).toString()}) parameters instead!`);return Mo.apply(this,ke)}),Ve=Object.create(Se,{constructor:{value:xe}});xe.prototype=Ve;var Re=new M0(rt,xe,Ve,gt,se,T,O,J);Re.baseClass&&(Re.baseClass.__derivedClasses??=[],Re.baseClass.__derivedClasses.push(Re));var In=new Xa(rt,Re,!0,!1,!1),on=new Xa(rt+"*",Re,!1,!1,!1),kn=new Xa(rt+" const*",Re,!1,!0,!1);return id[o]={pointerType:on,constPointerType:kn},od(mt,xe),[In,on,kn]})},Dh=o=>{for(;o.length;){var c=o.pop(),p=o.pop();p(c)}};function ld(o){for(var c=1;c<o.length;++c)if(o[c]!==null&&o[c].destructorFunction===void 0)return!0;return!1}function P0(o,c,p,v,M){if(o<c||o>p){var T=c==p?c:`${c} to ${p}`;M(`function ${v} called with ${o} arguments, expected ${T}`)}}function I0(o,c,p,v){var M=ld(o),T=o.length-2,F=[],O=["fn"];c&&O.push("thisWired");for(var H=0;H<T;++H)F.push(`arg${H}`),O.push(`arg${H}Wired`);F=F.join(","),O=O.join(",");var J=`return function (${F}) {
`;J+=`checkArgCount(arguments.length, minArgs, maxArgs, humanName, throwBindingError);
`,M&&(J+=`var destructors = [];
`);var rt=M?"destructors":"null",ut=["humanName","throwBindingError","invoker","fn","runDestructors","retType","classParam"];c&&(J+=`var thisWired = classParam['toWireType'](${rt}, this);
`);for(var H=0;H<T;++H)J+=`var arg${H}Wired = argType${H}['toWireType'](${rt}, arg${H});
`,ut.push(`argType${H}`);if(J+=(p||v?"var rv = ":"")+`invoker(${O});
`,M)J+=`runDestructors(destructors);
`;else for(var H=c?1:2;H<o.length;++H){var gt=H===1?"thisWired":"arg"+(H-2)+"Wired";o[H].destructorFunction!==null&&(J+=`${gt}_dtor(${gt});
`,ut.push(`${gt}_dtor`))}return p&&(J+=`var ret = retType['fromWireType'](rv);
return ret;
`),J+=`}
`,ut.push("checkArgCount","minArgs","maxArgs"),J=`if (arguments.length !== ${ut.length}){ throw new Error(humanName + "Expected ${ut.length} closure arguments " + arguments.length + " given."); }
${J}`,[ut,J]}function D0(o){for(var c=o.length-2,p=o.length-1;p>=2&&o[p].optional;--p)c--;return c}function $a(o,c,p,v,M,T){var F=c.length;F<2&&Me("argTypes array size mismatch! Must at least get return value and 'this' types!"),I(!T,"Async bindings are only supported with JSPI.");for(var O=c[1]!==null&&p!==null,H=ld(c),J=c[0].name!=="void",rt=F-2,ut=D0(c),gt=[o,Me,v,M,Dh,c[0],c[1]],mt=0;mt<F-2;++mt)gt.push(c[mt+2]);if(!H)for(var mt=O?1:2;mt<c.length;++mt)c[mt].destructorFunction!==null&&gt.push(c[mt].destructorFunction);gt.push(P0,ut,rt);let[bt,se]=I0(c,O,J,T);var Se=new Function(...bt,se)(...gt);return Ha(o,Se)}var Ya=(o,c)=>{for(var p=[],v=0;v<o;v++)p.push(Pt[c+v*4>>2]);return p},Fh=o=>{o=o.trim();let c=o.indexOf("(");return c===-1?o:(I(o.endsWith(")"),"Parentheses for argument names should match."),o.slice(0,c))},F0=(o,c,p,v,M,T,F,O,H)=>{var J=Ya(p,v);c=Xe(c),c=Fh(c),T=Di(M,T,O),li([],[o],rt=>{rt=rt[0];var ut=`${rt.name}.${c}`;function gt(){Wr(`Cannot call ${ut} due to unbound types`,J)}c.startsWith("@@")&&(c=Symbol[c.substring(2)]);var mt=rt.registeredClass.constructor;return mt[c]===void 0?(gt.argCount=p-1,mt[c]=gt):(Ph(mt,c,ut),mt[c].overloadTable[p-1]=gt),li([],J,bt=>{var se=[bt[0],null].concat(bt.slice(1)),Se=$a(ut,se,null,T,F,O);if(mt[c].overloadTable===void 0?(Se.argCount=p-1,mt[c]=Se):mt[c].overloadTable[p-1]=Se,rt.registeredClass.__derivedClasses)for(let xe of rt.registeredClass.__derivedClasses)xe.constructor.hasOwnProperty(c)||(xe.constructor[c]=Se);return[]}),[]})},L0=(o,c,p,v,M,T)=>{I(c>0);var F=Ya(c,p);M=Di(v,M),li([],[o],O=>{O=O[0];var H=`constructor ${O.name}`;if(O.registeredClass.constructor_body===void 0&&(O.registeredClass.constructor_body=[]),O.registeredClass.constructor_body[c-1]!==void 0)throw new yo(`Cannot register multiple constructors with identical number of parameters (${c-1}) for class '${O.name}'! Overload resolution is currently only performed using the parameter count, not actual type info!`);return O.registeredClass.constructor_body[c-1]=()=>{Wr(`Cannot construct ${O.name} due to unbound types`,F)},li([],F,J=>(J.splice(1,0,null),O.registeredClass.constructor_body[c-1]=$a(H,J,null,M,T),[])),[]})},U0=(o,c,p,v,M,T,F,O,H,J)=>{var rt=Ya(p,v);c=Xe(c),c=Fh(c),T=Di(M,T,H),li([],[o],ut=>{ut=ut[0];var gt=`${ut.name}.${c}`;c.startsWith("@@")&&(c=Symbol[c.substring(2)]),O&&ut.registeredClass.pureVirtualFunctions.push(c);function mt(){Wr(`Cannot call ${gt} due to unbound types`,rt)}var bt=ut.registeredClass.instancePrototype,se=bt[c];return se===void 0||se.overloadTable===void 0&&se.className!==ut.name&&se.argCount===p-2?(mt.argCount=p-2,mt.className=ut.name,bt[c]=mt):(Ph(bt,c,gt),bt[c].overloadTable[p-2]=mt),li([],rt,Se=>{var xe=$a(gt,Se,ut,T,F,H);return bt[c].overloadTable===void 0?(xe.argCount=p-2,bt[c]=xe):bt[c].overloadTable[p-2]=xe,[]}),[]})},hd=(o,c,p)=>(o instanceof Object||Me(`${p} with invalid "this": ${o}`),o instanceof c.registeredClass.constructor||Me(`${p} incompatible with "this" of type ${o.constructor.name}`),o.$$.ptr||Me(`cannot call emscripten binding method ${p} on deleted object`),Ga(o.$$.ptr,o.$$.ptrType.registeredClass,c.registeredClass)),N0=(o,c,p,v,M,T,F,O,H,J)=>{c=Xe(c),M=Di(v,M),li([],[o],rt=>{rt=rt[0];var ut=`${rt.name}.${c}`,gt={get(){Wr(`Cannot access ${ut} due to unbound types`,[p,F])},enumerable:!0,configurable:!0};return H?gt.set=()=>Wr(`Cannot access ${ut} due to unbound types`,[p,F]):gt.set=mt=>Me(ut+" is a read-only property"),Object.defineProperty(rt.registeredClass.instancePrototype,c,gt),li([],H?[p,F]:[p],mt=>{var bt=mt[0],se={get(){var xe=hd(this,rt,ut+" getter");return bt.fromWireType(M(T,xe))},enumerable:!0};if(H){H=Di(O,H);var Se=mt[1];se.set=function(xe){var Ve=hd(this,rt,ut+" setter"),Re=[];H(J,Ve,Se.toWireType(Re,xe)),Dh(Re)}}return Object.defineProperty(rt.registeredClass.instancePrototype,c,se),[]}),[]})},O0=(o,c,p)=>{o=Xe(o),li([],[c],v=>(v=v[0],e[o]=v.fromWireType(p),[]))},ud=[],Fi=[0,1,,1,null,1,!0,1,!1,1],Lh=o=>{o>9&&--Fi[o+1]===0&&(I(Fi[o]!==void 0,"Decref for unallocated handle."),Fi[o]=void 0,ud.push(o))},He={toValue:o=>(o||Me(`Cannot use deleted val. handle = ${o}`),I(o===2||Fi[o]!==void 0&&o%2===0,`invalid handle: ${o}`),Fi[o]),toHandle:o=>{switch(o){case void 0:return 2;case null:return 4;case!0:return 6;case!1:return 8;default:{let c=ud.pop()||Fi.length;return Fi[c]=o,Fi[c+1]=1,c}}}},fd={name:"emscripten::val",fromWireType:o=>{var c=He.toValue(o);return Lh(o),c},toWireType:(o,c)=>He.toHandle(c),argPackAdvance:Ii,readValueFromPointer:Wa,destructorFunction:null},dd=o=>Kn(o,fd),k0=(o,c,p)=>{switch(c){case 1:return p?function(v){return this.fromWireType(ot[v])}:function(v){return this.fromWireType(xt[v])};case 2:return p?function(v){return this.fromWireType(It[v>>1])}:function(v){return this.fromWireType(At[v>>1])};case 4:return p?function(v){return this.fromWireType(ft[v>>2])}:function(v){return this.fromWireType(Pt[v>>2])};default:throw new TypeError(`invalid integer width (${c}): ${o}`)}},B0=(o,c,p,v)=>{c=Xe(c);function M(){}M.values={},Kn(o,{name:c,constructor:M,fromWireType:function(T){return this.constructor.values[T]},toWireType:(T,F)=>F.value,argPackAdvance:Ii,readValueFromPointer:k0(c,p,v),destructorFunction:null}),Ih(c,M)},bo=(o,c)=>{var p=Hr[o];return p===void 0&&Me(`${c} has unknown type ${cd(o)}`),p},z0=(o,c,p)=>{var v=bo(o,"enum");c=Xe(c);var M=v.constructor,T=Object.create(v.constructor.prototype,{value:{value:p},constructor:{value:Ha(`${v.name}_${c}`,function(){})}});M.values[p]=T,M[c]=T},V0=(o,c)=>{switch(c){case 4:return function(p){return this.fromWireType(Y[p>>2])};case 8:return function(p){return this.fromWireType(he[p>>3])};default:throw new TypeError(`invalid float width (${c}): ${o}`)}},H0=(o,c,p)=>{c=Xe(c),Kn(o,{name:c,fromWireType:v=>v,toWireType:(v,M)=>{if(typeof M!="number"&&typeof M!="boolean")throw new TypeError(`Cannot convert ${Gr(M)} to ${this.name}`);return M},argPackAdvance:Ii,readValueFromPointer:V0(c,p),destructorFunction:null})},G0=(o,c,p,v,M,T,F,O)=>{var H=Ya(c,p);o=Xe(o),o=Fh(o),M=Di(v,M,F),Ih(o,function(){Wr(`Cannot call ${o} due to unbound types`,H)},c-1),li([],H,J=>{var rt=[J[0],null].concat(J.slice(1));return od(o,$a(o,rt,null,M,T,F),c-1),[]})},W0=(o,c,p,v,M)=>{c=Xe(c);let T=v===0,F=H=>H;if(T){var O=32-8*p;F=H=>H<<O>>>O,M=F(M)}Kn(o,{name:c,fromWireType:F,toWireType:(H,J)=>{if(typeof J!="number"&&typeof J!="boolean")throw new TypeError(`Cannot convert "${Gr(J)}" to ${c}`);return Qf(c,J,v,M),J},argPackAdvance:Ii,readValueFromPointer:Kf(c,p,v!==0),destructorFunction:null})},X0=(o,c,p)=>{var v=[Int8Array,Uint8Array,Int16Array,Uint16Array,Int32Array,Uint32Array,Float32Array,Float64Array,BigInt64Array,BigUint64Array],M=v[c];function T(F){var O=Pt[F>>2],H=Pt[F+4>>2];return new M(ot.buffer,H,O)}p=Xe(p),Kn(o,{name:p,fromWireType:T,argPackAdvance:Ii,readValueFromPointer:T},{ignoreDuplicateRegistrations:!0})},q0=Object.assign({optional:!0},fd),$0=(o,c)=>{Kn(o,q0)},Xr=(o,c,p)=>(I(typeof p=="number","stringToUTF8(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),ae(o,xt,c,p)),Y0=(o,c)=>{c=Xe(c);var p=!0;Kn(o,{name:c,fromWireType(v){var M=Pt[v>>2],T=v+4,F;if(p)for(var O=T,H=0;H<=M;++H){var J=T+H;if(H==M||xt[J]==0){var rt=J-O,ut=Zn(O,rt);F===void 0?F=ut:(F+="\0",F+=ut),O=J+1}}else{for(var gt=new Array(M),H=0;H<M;++H)gt[H]=String.fromCharCode(xt[T+H]);F=gt.join("")}return hi(v),F},toWireType(v,M){M instanceof ArrayBuffer&&(M=new Uint8Array(M));var T,F=typeof M=="string";F||ArrayBuffer.isView(M)&&M.BYTES_PER_ELEMENT==1||Me("Cannot pass non-string to std::string"),p&&F?T=zt(M):T=M.length;var O=kh(4+T+1),H=O+4;if(Pt[O>>2]=T,F)if(p)Xr(M,H,T+1);else for(var J=0;J<T;++J){var rt=M.charCodeAt(J);rt>255&&(hi(O),Me("String has UTF-16 code units that do not fit in 8 bits")),xt[H+J]=rt}else xt.set(M,H);return v!==null&&v.push(hi,O),O},argPackAdvance:Ii,readValueFromPointer:Wa,destructorFunction(v){hi(v)}})},pd=typeof TextDecoder<"u"?new TextDecoder("utf-16le"):void 0,j0=(o,c)=>{I(o%2==0,"Pointer passed to UTF16ToString must be aligned to two bytes!");for(var p=o>>1,v=p+c/2,M=p;!(M>=v)&&At[M];)++M;if(M-p>16&&pd)return pd.decode(At.subarray(p,M));for(var T="",F=p;!(F>=v);++F){var O=At[F];if(O==0)break;T+=String.fromCharCode(O)}return T},Z0=(o,c,p)=>{if(I(c%2==0,"Pointer passed to stringToUTF16 must be aligned to two bytes!"),I(typeof p=="number","stringToUTF16(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),p??=2147483647,p<2)return 0;p-=2;for(var v=c,M=p<o.length*2?p/2:o.length,T=0;T<M;++T){var F=o.charCodeAt(T);It[c>>1]=F,c+=2}return It[c>>1]=0,c-v},J0=o=>o.length*2,K0=(o,c)=>{I(o%4==0,"Pointer passed to UTF32ToString must be aligned to four bytes!");for(var p="",v=0;!(v>=c/4);v++){var M=ft[o+v*4>>2];if(!M)break;p+=String.fromCodePoint(M)}return p},Q0=(o,c,p)=>{if(I(c%4==0,"Pointer passed to stringToUTF32 must be aligned to four bytes!"),I(typeof p=="number","stringToUTF32(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),p??=2147483647,p<4)return 0;for(var v=c,M=v+p-4,T=0;T<o.length;++T){var F=o.codePointAt(T);if(F>65535&&T++,ft[c>>2]=F,c+=4,c+4>M)break}return ft[c>>2]=0,c-v},t_=o=>{for(var c=0,p=0;p<o.length;++p){var v=o.codePointAt(p);v>65535&&p++,c+=4}return c},e_=(o,c,p)=>{p=Xe(p);var v,M,T,F;c===2?(v=j0,M=Z0,F=J0,T=O=>At[O>>1]):c===4&&(v=K0,M=Q0,F=t_,T=O=>Pt[O>>2]),Kn(o,{name:p,fromWireType:O=>{for(var H=Pt[O>>2],J,rt=O+4,ut=0;ut<=H;++ut){var gt=O+4+ut*c;if(ut==H||T(gt)==0){var mt=gt-rt,bt=v(rt,mt);J===void 0?J=bt:(J+="\0",J+=bt),rt=gt+c}}return hi(O),J},toWireType:(O,H)=>{typeof H!="string"&&Me(`Cannot pass non-string to C++ string type ${p}`);var J=F(H),rt=kh(4+J+c);return Pt[rt>>2]=J/c,M(H,rt+4,J+c),O!==null&&O.push(hi,rt),rt},argPackAdvance:Ii,readValueFromPointer:Wa,destructorFunction(O){hi(O)}})},n_=(o,c)=>{dd(o)},i_=(o,c)=>{c=Xe(c),Kn(o,{isVoid:!0,name:c,argPackAdvance:0,fromWireType:()=>{},toWireType:(p,v)=>{}})},r_=()=>{throw new X},md=(o,c,p)=>{var v=[],M=o.toWireType(v,p);return v.length&&(Pt[c>>2]=He.toHandle(v)),M},s_=(o,c,p)=>(o=He.toValue(o),c=bo(c,"emval::as"),md(c,p,o)),o_=(o,c)=>(o=He.toValue(o),c=bo(c,"emval::as"),c.toWireType(null,o)),ja=[],a_=(o,c,p,v)=>(o=ja[o],c=He.toValue(c),o(null,c,p,v)),c_={},Uh=o=>{var c=c_[o];return c===void 0?Xe(o):c},l_=(o,c,p,v,M)=>(o=ja[o],c=He.toValue(c),p=Uh(p),o(c,c[p],v,M)),gd=()=>globalThis,h_=o=>o===0?He.toHandle(gd()):(o=Uh(o),He.toHandle(gd()[o])),u_=o=>{var c=ja.length;return ja.push(o),c},f_=(o,c)=>{for(var p=new Array(o),v=0;v<o;++v)p[v]=bo(Pt[c+v*4>>2],`parameter ${v}`);return p},d_=(o,c,p)=>{var v=f_(o,c),M=v.shift();o--;var T=`return function (obj, func, destructorsRef, args) {
`,F=0,O=[];p===0&&O.push("obj");for(var H=["retType"],J=[M],rt=0;rt<o;++rt)O.push(`arg${rt}`),H.push(`argType${rt}`),J.push(v[rt]),T+=`  var arg${rt} = argType${rt}.readValueFromPointer(args${F?"+"+F:""});
`,F+=v[rt].argPackAdvance;var ut=p===1?"new func":"func.call";T+=`  var rv = ${ut}(${O.join(", ")});
`,M.isVoid||(H.push("emval_returnValue"),J.push(md),T+=`  return emval_returnValue(retType, destructorsRef, rv);
`),T+=`};
`;var gt=new Function(...H,T)(...J),mt=`methodCaller<(${v.map(bt=>bt.name).join(", ")}) => ${M.name}>`;return u_(Ha(mt,gt))},p_=(o,c)=>(o=He.toValue(o),c=He.toValue(c),He.toHandle(o[c])),m_=o=>{o>9&&(Fi[o+1]+=1)},g_=o=>(o=He.toValue(o),typeof o=="number"),__=o=>(o=He.toValue(o),typeof o=="string"),v_=()=>He.toHandle([]),y_=o=>He.toHandle(Uh(o)),x_=o=>{var c=He.toValue(o);Dh(c),Lh(o)},b_=(o,c)=>{o=bo(o,"_emval_take_value");var p=o.readValueFromPointer(c);return He.toHandle(p)},S_=o=>{throw o=He.toValue(o),o},M_=o=>o%4===0&&(o%100!==0||o%400===0),w_=[0,31,60,91,121,152,182,213,244,274,305,335],E_=[0,31,59,90,120,151,181,212,243,273,304,334],_d=o=>{var c=M_(o.getFullYear()),p=c?w_:E_,v=p[o.getMonth()]+o.getDate()-1;return v},T_=9007199254740992,A_=-9007199254740992,Nh=o=>o<A_||o>T_?NaN:Number(o);function C_(o,c){o=Nh(o);var p=new Date(o*1e3);ft[c>>2]=p.getSeconds(),ft[c+4>>2]=p.getMinutes(),ft[c+8>>2]=p.getHours(),ft[c+12>>2]=p.getDate(),ft[c+16>>2]=p.getMonth(),ft[c+20>>2]=p.getFullYear()-1900,ft[c+24>>2]=p.getDay();var v=_d(p)|0;ft[c+28>>2]=v,ft[c+36>>2]=-(p.getTimezoneOffset()*60);var M=new Date(p.getFullYear(),0,1),T=new Date(p.getFullYear(),6,1).getTimezoneOffset(),F=M.getTimezoneOffset(),O=(T!=F&&p.getTimezoneOffset()==Math.min(F,T))|0;ft[c+32>>2]=O}var R_=function(o){var c=(()=>{var p=new Date(ft[o+20>>2]+1900,ft[o+16>>2],ft[o+12>>2],ft[o+8>>2],ft[o+4>>2],ft[o>>2],0),v=ft[o+32>>2],M=p.getTimezoneOffset(),T=new Date(p.getFullYear(),0,1),F=new Date(p.getFullYear(),6,1).getTimezoneOffset(),O=T.getTimezoneOffset(),H=Math.min(O,F);if(v<0)ft[o+32>>2]=+(F!=O&&H==M);else if(v>0!=(H==M)){var J=Math.max(O,F),rt=v>0?H:J;p.setTime(p.getTime()+(rt-M)*6e4)}ft[o+24>>2]=p.getDay();var ut=_d(p)|0;ft[o+28>>2]=ut,ft[o>>2]=p.getSeconds(),ft[o+4>>2]=p.getMinutes(),ft[o+8>>2]=p.getHours(),ft[o+12>>2]=p.getDate(),ft[o+16>>2]=p.getMonth(),ft[o+20>>2]=p.getYear();var gt=p.getTime();return isNaN(gt)?-1:gt/1e3})();return BigInt(c)},P_=(o,c,p,v)=>{var M=new Date().getFullYear(),T=new Date(M,0,1),F=new Date(M,6,1),O=T.getTimezoneOffset(),H=F.getTimezoneOffset(),J=Math.max(O,H);Pt[o>>2]=J*60,ft[c>>2]=+(O!=H);var rt=mt=>{var bt=mt>=0?"-":"+",se=Math.abs(mt),Se=String(Math.floor(se/60)).padStart(2,"0"),xe=String(se%60).padStart(2,"0");return`UTC${bt}${Se}${xe}`},ut=rt(O),gt=rt(H);I(ut),I(gt),I(zt(ut)<=16,`timezone name truncated to fit in TZNAME_MAX (${ut})`),I(zt(gt)<=16,`timezone name truncated to fit in TZNAME_MAX (${gt})`),H<O?(Xr(ut,p,17),Xr(gt,v,17)):(Xr(ut,v,17),Xr(gt,p,17))},vd=()=>performance.now(),yd=()=>Date.now(),I_=1,D_=o=>o>=0&&o<=3;function F_(o,c,p){if(c=Nh(c),!D_(o))return 28;var v;if(o===0)v=yd();else if(I_)v=vd();else return 52;var M=Math.round(v*1e3*1e3);return Gt[p>>3]=BigInt(M),0}var Za=[],L_=(o,c)=>{I(Array.isArray(Za)),I(c%16==0),Za.length=0;for(var p;p=xt[o++];){var v=String.fromCharCode(p),M=["d","f","i","p"];M.push("j"),I(M.includes(v),`Invalid character ${p}("${v}") in readEmAsmArgs! Use only [${M}], and do not specify "v" for void return argument.`);var T=p!=105;T&=p!=112,c+=T&&c%8?4:0,Za.push(p==112?Pt[c>>2]:p==106?Gt[c>>3]:p==105?ft[c>>2]:he[c>>3]),c+=T?8:4}return Za},U_=(o,c,p)=>{var v=L_(c,p);return I(Ed.hasOwnProperty(o),`No EM_ASM constant found at address ${o}.  The loaded WebAssembly file is likely out of sync with the generated JavaScript.`),Ed[o](...v)},N_=(o,c,p)=>U_(o,c,p),xd=()=>2147483648,O_=()=>xd(),k_=(o,c)=>(I(c,"alignment argument is required"),Math.ceil(o/c)*c),B_=o=>{var c=at.buffer,p=(o-c.byteLength+65535)/65536|0;try{return at.grow(p),Ae(),1}catch(v){S(`growMemory: Attempted to grow heap from ${c.byteLength} bytes to ${o} bytes, but got error: ${v}`)}},z_=o=>{var c=xt.length;o>>>=0,I(o>c);var p=xd();if(o>p)return S(`Cannot enlarge memory, requested ${o} bytes, but the limit is ${p} bytes!`),!1;for(var v=1;v<=4;v*=2){var M=c*(1+.2/v);M=Math.min(M,o+100663296);var T=Math.min(p,k_(Math.max(o,M),65536)),F=B_(T);if(F)return!0}return S(`Failed to grow the heap from ${c} bytes to ${T} bytes, not enough memory!`),!1},Oh={},V_=()=>h||"./this.program",So=()=>{if(!So.strings){var o=(typeof navigator=="object"&&navigator.language||"C").replace("-","_")+".UTF-8",c={USER:"web_user",LOGNAME:"web_user",PATH:"/",PWD:"/",HOME:"/home/web_user",LANG:o,_:V_()};for(var p in Oh)Oh[p]===void 0?delete c[p]:c[p]=Oh[p];var v=[];for(var p in c)v.push(`${p}=${c[p]}`);So.strings=v}return So.strings},H_=(o,c)=>{var p=0,v=0;for(var M of So()){var T=c+p;Pt[o+v>>2]=T,p+=Xr(M,T,1/0)+1,v+=4}return 0},G_=(o,c)=>{var p=So();Pt[o>>2]=p.length;var v=0;for(var M of p)v+=zt(M)+1;return Pt[c>>2]=v,0},bd=0,Sd=()=>vt||bd>0,W_=o=>{N=o,Sd()||(e.onExit?.(o),R=!0),d(o,new pe(o))},X_=(o,c)=>{if(N=o,cx(),Sd()&&!c){var p=`program exited (with status: ${o}), but keepRuntimeAlive() is set (counter=${bd}) due to an async operation, so halting execution but not exiting the runtime or preventing further async execution (you can use emscripten_force_exit, if you want to force a true shutdown)`;ee?.(p),S(p)}W_(o)},q_=X_;function $_(o){try{var c=be.getStreamFromFD(o);return D.close(c),0}catch(p){if(typeof D>"u"||p.name!=="ErrnoError")throw p;return p.errno}}var Y_=(o,c,p,v)=>{for(var M=0,T=0;T<p;T++){var F=Pt[c>>2],O=Pt[c+4>>2];c+=8;var H=D.read(o,ot,F,O,v);if(H<0)return-1;if(M+=H,H<O)break;typeof v<"u"&&(v+=H)}return M};function j_(o,c,p,v){try{var M=be.getStreamFromFD(o),T=Y_(M,c,p);return Pt[v>>2]=T,0}catch(F){if(typeof D>"u"||F.name!=="ErrnoError")throw F;return F.errno}}function Z_(o,c,p,v){c=Nh(c);try{if(isNaN(c))return 61;var M=be.getStreamFromFD(o);return D.llseek(M,c,p),Gt[v>>3]=BigInt(M.position),M.getdents&&c===0&&p===0&&(M.getdents=null),0}catch(T){if(typeof D>"u"||T.name!=="ErrnoError")throw T;return T.errno}}var J_=(o,c,p,v)=>{for(var M=0,T=0;T<p;T++){var F=Pt[c>>2],O=Pt[c+4>>2];c+=8;var H=D.write(o,ot,F,O,v);if(H<0)return-1;if(M+=H,H<O)break;typeof v<"u"&&(v+=H)}return M};function K_(o,c,p,v){try{var M=be.getStreamFromFD(o),T=J_(M,c,p);return Pt[v>>2]=T,0}catch(F){if(typeof D>"u"||F.name!=="ErrnoError")throw F;return F.errno}}var Q_=o=>o,tv=o=>{var c=e["_"+o];return I(c,"Cannot call unknown function "+o+", make sure it is exported"),c},ev=(o,c)=>{I(o.length>=0,"writeArrayToMemory array must have a length (should be an array or typed array)"),ot.set(o,c)},Ja=o=>Id(o),nv=o=>{var c=zt(o)+1,p=Ja(c);return Xr(o,p,c),p},Md=(o,c,p,v,M)=>{var T={string:bt=>{var se=0;return bt!=null&&bt!==0&&(se=nv(bt)),se},array:bt=>{var se=Ja(bt.length);return ev(bt,se),se}};function F(bt){return c==="string"?Zn(bt):c==="boolean"?!!bt:bt}var O=tv(o),H=[],J=0;if(I(c!=="array",'Return type should not be "array".'),v)for(var rt=0;rt<v.length;rt++){var ut=T[p[rt]];ut?(J===0&&(J=pt()),H[rt]=ut(v[rt])):H[rt]=v[rt]}var gt=O(...H);function mt(bt){return J!==0&&ct(J),F(bt)}return gt=mt(gt),gt},iv=(o,c,p,v)=>(...M)=>Md(o,c,p,M,v),rv=(...o)=>D.createPath(...o),sv=(...o)=>D.unlink(...o),ov=(...o)=>D.createLazyFile(...o),av=(...o)=>D.createDevice(...o),cv=o=>Ka(o),lv=o=>Vh(o),hv=o=>{var c=pt(),p=Ja(4),v=Ja(4);Fd(o,p,v);var M=Pt[p>>2],T=Pt[v>>2],F=Zn(M);hi(M);var O;return T&&(O=Zn(T),hi(T)),ct(c),[F,O]},wd=o=>hv(o);D.createPreloadedFile=dn,D.staticInit(),y0(),A0(),I(Fi.length===10),e.noExitRuntime&&(vt=e.noExitRuntime),e.preloadPlugins&&(Ne=e.preloadPlugins),e.print&&(w=e.print),e.printErr&&(S=e.printErr),e.wasmBinary&&(A=e.wasmBinary),dv(),e.arguments&&(u=e.arguments),e.thisProgram&&(h=e.thisProgram),I(typeof e.memoryInitializerPrefixURL>"u","Module.memoryInitializerPrefixURL option was removed, use Module.locateFile instead"),I(typeof e.pthreadMainPrefixURL>"u","Module.pthreadMainPrefixURL option was removed, use Module.locateFile instead"),I(typeof e.cdInitializerPrefixURL>"u","Module.cdInitializerPrefixURL option was removed, use Module.locateFile instead"),I(typeof e.filePackagePrefixURL>"u","Module.filePackagePrefixURL option was removed, use Module.locateFile instead"),I(typeof e.read>"u","Module.read option was removed"),I(typeof e.readAsync>"u","Module.readAsync option was removed (modify readAsync in JS)"),I(typeof e.readBinary>"u","Module.readBinary option was removed (modify readBinary in JS)"),I(typeof e.setWindowTitle>"u","Module.setWindowTitle option was removed (modify emscripten_set_window_title in JS)"),I(typeof e.TOTAL_MEMORY>"u","Module.TOTAL_MEMORY has been renamed Module.INITIAL_MEMORY"),I(typeof e.ENVIRONMENT>"u","Module.ENVIRONMENT has been deprecated. To force the environment, use the ENVIRONMENT compile-time option (for example, -sENVIRONMENT=web or -sENVIRONMENT=node)"),I(typeof e.STACK_SIZE>"u","STACK_SIZE can no longer be set at runtime.  Use -sSTACK_SIZE at link time"),I(typeof e.wasmMemory>"u","Use of `wasmMemory` detected.  Use -sIMPORTED_MEMORY to define wasmMemory externally"),I(typeof e.INITIAL_MEMORY>"u","Detected runtime INITIAL_MEMORY setting.  Use -sIMPORTED_MEMORY to define wasmMemory dynamically"),e.addRunDependency=dt,e.removeRunDependency=yt,e.ccall=Md,e.cwrap=iv,e.FS_createPreloadedFile=dn,e.FS_unlink=sv,e.FS_createPath=rv,e.FS_createDevice=av,e.FS=D,e.FS_createDataFile=Pe,e.FS_createLazyFile=ov,e.MEMFS=Yt;var uv=["writeI53ToI64","writeI53ToI64Clamped","writeI53ToI64Signaling","writeI53ToU64Clamped","writeI53ToU64Signaling","readI53FromI64","readI53FromU64","convertI32PairToI53","convertI32PairToI53Checked","convertU32PairToI53","getTempRet0","zeroMemory","withStackSave","inetPton4","inetNtop4","inetPton6","inetNtop6","readSockaddr","writeSockaddr","emscriptenLog","runMainThreadEmAsm","jstoi_q","autoResumeAudioContext","getDynCaller","dynCall","handleException","runtimeKeepalivePush","runtimeKeepalivePop","callUserCallback","maybeExit","asmjsMangle","HandleAllocator","getNativeTypeSize","addOnInit","addOnPostCtor","addOnPreMain","addOnExit","STACK_SIZE","STACK_ALIGN","POINTER_SIZE","ASSERTIONS","uleb128Encode","sigToWasmTypes","generateFuncType","convertJsFunctionToWasm","getEmptyTableSlot","updateTableMap","getFunctionAddress","addFunction","removeFunction","reallyNegative","unSign","strLen","reSign","formatString","intArrayToString","stringToAscii","stringToNewUTF8","registerKeyEventCallback","maybeCStringToJsString","findEventTarget","getBoundingClientRect","fillMouseEventData","registerMouseEventCallback","registerWheelEventCallback","registerUiEventCallback","registerFocusEventCallback","fillDeviceOrientationEventData","registerDeviceOrientationEventCallback","fillDeviceMotionEventData","registerDeviceMotionEventCallback","screenOrientation","fillOrientationChangeEventData","registerOrientationChangeEventCallback","fillFullscreenChangeEventData","registerFullscreenChangeEventCallback","JSEvents_requestFullscreen","JSEvents_resizeCanvasForFullscreen","registerRestoreOldStyle","hideEverythingExceptGivenElement","restoreHiddenElements","setLetterbox","softFullscreenResizeWebGLRenderTarget","doRequestFullscreen","fillPointerlockChangeEventData","registerPointerlockChangeEventCallback","registerPointerlockErrorEventCallback","requestPointerLock","fillVisibilityChangeEventData","registerVisibilityChangeEventCallback","registerTouchEventCallback","fillGamepadEventData","registerGamepadEventCallback","registerBeforeUnloadEventCallback","fillBatteryEventData","battery","registerBatteryEventCallback","setCanvasElementSize","getCanvasElementSize","jsStackTrace","getCallstack","convertPCtoSourceLocation","wasiRightsToMuslOFlags","wasiOFlagsToMuslOFlags","safeSetTimeout","setImmediateWrapped","safeRequestAnimationFrame","clearImmediateWrapped","registerPostMainLoop","registerPreMainLoop","getPromise","makePromise","idsToPromises","makePromiseCallback","Browser_asyncPrepareDataCounter","arraySum","addDays","getSocketFromFD","getSocketAddress","FS_mkdirTree","_setNetworkCallback","heapObjectForWebGLType","toTypedArrayIndex","webgl_enable_ANGLE_instanced_arrays","webgl_enable_OES_vertex_array_object","webgl_enable_WEBGL_draw_buffers","webgl_enable_WEBGL_multi_draw","webgl_enable_EXT_polygon_offset_clamp","webgl_enable_EXT_clip_control","webgl_enable_WEBGL_polygon_mode","emscriptenWebGLGet","computeUnpackAlignedImageSize","colorChannelsInGlTextureFormat","emscriptenWebGLGetTexPixelData","emscriptenWebGLGetUniform","webglGetUniformLocation","webglPrepareUniformLocationsBeforeFirstUse","webglGetLeftBracePos","emscriptenWebGLGetVertexAttrib","__glGetActiveAttribOrUniform","writeGLArray","registerWebGlEventCallback","runAndAbortIfError","ALLOC_NORMAL","ALLOC_STACK","allocate","writeStringToMemory","writeAsciiToMemory","demangle","stackTrace","getFunctionArgsName","createJsInvokerSignature","PureVirtualError","registerInheritedInstance","unregisterInheritedInstance","getInheritedInstanceCount","getLiveInheritedInstances","setDelayFunction","count_emval_handles"];uv.forEach(Ft);var fv=["run","out","err","callMain","abort","wasmMemory","wasmExports","HEAPF32","HEAPF64","HEAP8","HEAPU8","HEAP16","HEAPU16","HEAP32","HEAPU32","HEAP64","HEAPU64","writeStackCookie","checkStackCookie","INT53_MAX","INT53_MIN","bigintToI53Checked","stackSave","stackRestore","stackAlloc","setTempRet0","ptrToString","exitJS","getHeapMax","growMemory","ENV","ERRNO_CODES","strError","DNS","Protocols","Sockets","timers","warnOnce","readEmAsmArgsArray","readEmAsmArgs","runEmAsmFunction","getExecutableName","keepRuntimeAlive","asyncLoad","alignMemory","mmapAlloc","wasmTable","getUniqueRunDependency","noExitRuntime","addOnPreRun","addOnPostRun","freeTableIndexes","functionsInTableMap","setValue","getValue","PATH","PATH_FS","UTF8Decoder","UTF8ArrayToString","UTF8ToString","stringToUTF8Array","stringToUTF8","lengthBytesUTF8","intArrayFromString","AsciiToString","UTF16Decoder","UTF16ToString","stringToUTF16","lengthBytesUTF16","UTF32ToString","stringToUTF32","lengthBytesUTF32","stringToUTF8OnStack","writeArrayToMemory","JSEvents","specialHTMLTargets","findCanvasEventTarget","currentFullscreenStrategy","restoreOldWindowedStyle","UNWIND_CACHE","ExitStatus","getEnvStrings","checkWasiClock","doReadv","doWritev","initRandomFill","randomFill","emSetImmediate","emClearImmediate_deps","emClearImmediate","promiseMap","uncaughtExceptionCount","exceptionLast","exceptionCaught","ExceptionInfo","findMatchingCatch","getExceptionMessageCommon","Browser","requestFullscreen","requestFullScreen","setCanvasSize","getUserMedia","createContext","getPreloadedImageData__data","wget","MONTH_DAYS_REGULAR","MONTH_DAYS_LEAP","MONTH_DAYS_REGULAR_CUMULATIVE","MONTH_DAYS_LEAP_CUMULATIVE","isLeapYear","ydayFromDate","SYSCALLS","preloadPlugins","FS_modeStringToFlags","FS_getMode","FS_stdin_getChar_buffer","FS_stdin_getChar","FS_readFile","FS_root","FS_mounts","FS_devices","FS_streams","FS_nextInode","FS_nameTable","FS_currentPath","FS_initialized","FS_ignorePermissions","FS_filesystems","FS_syncFSRequests","FS_readFiles","FS_lookupPath","FS_getPath","FS_hashName","FS_hashAddNode","FS_hashRemoveNode","FS_lookupNode","FS_createNode","FS_destroyNode","FS_isRoot","FS_isMountpoint","FS_isFile","FS_isDir","FS_isLink","FS_isChrdev","FS_isBlkdev","FS_isFIFO","FS_isSocket","FS_flagsToPermissionString","FS_nodePermissions","FS_mayLookup","FS_mayCreate","FS_mayDelete","FS_mayOpen","FS_checkOpExists","FS_nextfd","FS_getStreamChecked","FS_getStream","FS_createStream","FS_closeStream","FS_dupStream","FS_doSetAttr","FS_chrdev_stream_ops","FS_major","FS_minor","FS_makedev","FS_registerDevice","FS_getDevice","FS_getMounts","FS_syncfs","FS_mount","FS_unmount","FS_lookup","FS_mknod","FS_statfs","FS_statfsStream","FS_statfsNode","FS_create","FS_mkdir","FS_mkdev","FS_symlink","FS_rename","FS_rmdir","FS_readdir","FS_readlink","FS_stat","FS_fstat","FS_lstat","FS_doChmod","FS_chmod","FS_lchmod","FS_fchmod","FS_doChown","FS_chown","FS_lchown","FS_fchown","FS_doTruncate","FS_truncate","FS_ftruncate","FS_utime","FS_open","FS_close","FS_isClosed","FS_llseek","FS_read","FS_write","FS_mmap","FS_msync","FS_ioctl","FS_writeFile","FS_cwd","FS_chdir","FS_createDefaultDirectories","FS_createDefaultDevices","FS_createSpecialDirectories","FS_createStandardStreams","FS_staticInit","FS_init","FS_quit","FS_findObject","FS_analyzePath","FS_createFile","FS_forceLoadFile","FS_absolutePath","FS_createFolder","FS_createLink","FS_joinPath","FS_mmapAlloc","FS_standardizePath","TTY","PIPEFS","SOCKFS","tempFixedLengthArray","miniTempWebGLFloatBuffers","miniTempWebGLIntBuffers","GL","AL","GLUT","EGL","GLEW","IDBStore","SDL","SDL_gfx","allocateUTF8","allocateUTF8OnStack","print","printErr","jstoi_s","InternalError","BindingError","throwInternalError","throwBindingError","registeredTypes","awaitingDependencies","typeDependencies","tupleRegistrations","structRegistrations","sharedRegisterType","whenDependentTypesAreResolved","getTypeName","getFunctionName","heap32VectorToArray","requireRegisteredType","usesDestructorStack","checkArgCount","getRequiredArgCount","createJsInvoker","UnboundTypeError","GenericWireTypeSize","EmValType","EmValOptionalType","throwUnboundTypeError","ensureOverloadTable","exposePublicSymbol","replacePublicSymbol","createNamedFunction","embindRepr","registeredInstances","getBasestPointer","getInheritedInstance","registeredPointers","registerType","integerReadValueFromPointer","enumReadValueFromPointer","floatReadValueFromPointer","assertIntegerRange","readPointer","runDestructors","craftInvokerFunction","embind__requireFunction","genericPointerToWireType","constNoSmartPtrRawPointerToWireType","nonConstNoSmartPtrRawPointerToWireType","init_RegisteredPointer","RegisteredPointer","RegisteredPointer_fromWireType","runDestructor","releaseClassHandle","finalizationRegistry","detachFinalizer_deps","detachFinalizer","attachFinalizer","makeClassHandle","init_ClassHandle","ClassHandle","throwInstanceAlreadyDeleted","deletionQueue","flushPendingDeletes","delayFunction","RegisteredClass","shallowCopyInternalPointer","downcastPointer","upcastPointer","validateThis","char_0","char_9","makeLegalFunctionName","emval_freelist","emval_handles","emval_symbols","getStringOrSymbol","Emval","emval_get_global","emval_returnValue","emval_lookupTypes","emval_methodCallers","emval_addMethodCaller"];fv.forEach(Ht),e.incrementExceptionRefcount=cv,e.decrementExceptionRefcount=lv,e.getExceptionMessage=wd;function dv(){G("fetchSettings")}var Ed={707192:()=>{typeof e<"u"&&"mjDISABLESTRING mjENABLESTRING mjFRAMESTRING mjLABELSTRING mjRNDSTRING mjTIMERSTRING mjVISSTRING".split(" ").forEach(function(o){Object.defineProperty(e,o,{get:function(){return e["get_"+o]()},set:function(c){},enumerable:!0,configurable:!0})})}},Td=$("___getTypeName"),kh=$("_malloc"),pv=$("___cxa_free_exception"),Bh=$("_fflush"),hi=$("_free"),zh=$("_emscripten_stack_get_end"),mv=$("_emscripten_stack_get_base"),Ad=$("_strerror"),St=$("_setThrew"),Cd=$("__emscripten_tempret_set"),Rd=$("_emscripten_stack_init"),gv=$("_emscripten_stack_get_free"),Pd=$("__emscripten_stack_restore"),Id=$("__emscripten_stack_alloc"),Dd=$("_emscripten_stack_get_current"),Vh=$("___cxa_decrement_exception_refcount"),Ka=$("___cxa_increment_exception_refcount"),Fd=$("___get_exception_message"),Ld=$("___cxa_can_catch"),Ud=$("___cxa_get_exception_ptr");function _v(o){Td=Bt("__getTypeName",1),kh=Bt("malloc",1),pv=Bt("__cxa_free_exception",1),Bh=Bt("fflush",1),hi=Bt("free",1),zh=o.emscripten_stack_get_end,mv=o.emscripten_stack_get_base,Ad=Bt("strerror",1),St=Bt("setThrew",2),Cd=Bt("_emscripten_tempret_set",1),Rd=o.emscripten_stack_init,gv=o.emscripten_stack_get_free,Pd=o._emscripten_stack_restore,Id=o._emscripten_stack_alloc,Dd=o.emscripten_stack_get_current,Vh=Bt("__cxa_decrement_exception_refcount",1),Ka=Bt("__cxa_increment_exception_refcount",1),Fd=Bt("__get_exception_message",3),Ld=Bt("__cxa_can_catch",3),Ud=Bt("__cxa_get_exception_ptr",1)}var Nd={__assert_fail:Zi,__cxa_begin_catch:Ua,__cxa_current_primary_exception:ys,__cxa_end_catch:xs,__cxa_find_matching_catch_2:wh,__cxa_find_matching_catch_3:Eh,__cxa_find_matching_catch_4:Th,__cxa_rethrow:Na,__cxa_rethrow_primary_exception:Ah,__cxa_throw:k,__cxa_uncaught_exceptions:tt,__resumeException:lt,__syscall_dup3:sn,__syscall_fcntl64:Ji,__syscall_fstat64:n0,__syscall_ioctl:i0,__syscall_lstat64:r0,__syscall_newfstatat:s0,__syscall_openat:o0,__syscall_stat64:a0,_abort_js:c0,_embind_register_bigint:h0,_embind_register_bool:u0,_embind_register_class:R0,_embind_register_class_class_function:F0,_embind_register_class_constructor:L0,_embind_register_class_function:U0,_embind_register_class_property:N0,_embind_register_constant:O0,_embind_register_emval:dd,_embind_register_enum:B0,_embind_register_enum_value:z0,_embind_register_float:H0,_embind_register_function:G0,_embind_register_integer:W0,_embind_register_memory_view:X0,_embind_register_optional:$0,_embind_register_std_string:Y0,_embind_register_std_wstring:e_,_embind_register_user_type:n_,_embind_register_void:i_,_emscripten_throw_longjmp:r_,_emval_as:s_,_emval_as_int64:o_,_emval_call:a_,_emval_call_method:l_,_emval_decref:Lh,_emval_get_global:h_,_emval_get_method_caller:d_,_emval_get_property:p_,_emval_incref:m_,_emval_is_number:g_,_emval_is_string:__,_emval_new_array:v_,_emval_new_cstring:y_,_emval_run_destructors:x_,_emval_take_value:b_,_emval_throw:S_,_localtime_js:C_,_mktime_js:R_,_tzset_js:P_,clock_time_get:F_,emscripten_asm_const_int:N_,emscripten_date_now:yd,emscripten_get_heap_max:O_,emscripten_get_now:vd,emscripten_resize_heap:z_,environ_get:H_,environ_sizes_get:G_,exit:q_,fd_close:$_,fd_read:j_,fd_seek:Z_,fd_write:K_,invoke_ddd:Zy,invoke_dddi:cy,invoke_dddidi:ly,invoke_ddidi:ay,invoke_di:hy,invoke_didd:By,invoke_dii:Kv,invoke_diii:Dv,invoke_diiii:oy,invoke_diiiidd:ry,invoke_diiiidi:Uv,invoke_diiiii:Tv,invoke_diiiiii:Vv,invoke_diiiiiii:uy,invoke_diiiiiiiii:Bv,invoke_diiiiiiiiiiii:zv,invoke_fiii:rx,invoke_i:Av,invoke_id:wy,invoke_ii:xv,invoke_iid:by,invoke_iidiii:jv,invoke_iidiiid:$v,invoke_iidiiiiidi:Zv,invoke_iii:vv,invoke_iiid:Jv,invoke_iiididdddddd:Yv,invoke_iiidiiiiiiii:qv,invoke_iiii:Mv,invoke_iiiidddiiiii:dy,invoke_iiiii:Iv,invoke_iiiiid:Ny,invoke_iiiiii:Ry,invoke_iiiiiii:My,invoke_iiiiiiii:xy,invoke_iiiiiiiidd:Oy,invoke_iiiiiiiii:iy,invoke_iiiiiiiiid:jy,invoke_iiiiiiiiii:Ay,invoke_iiiiiiiiiidddiiiiiiiii:Xv,invoke_iiiiiiiiiii:Ey,invoke_iiiiiiiiiiii:sx,invoke_iiiiiiiiiiiii:ix,invoke_iiiiiiiiiiiiii:Hy,invoke_iiij:Cy,invoke_iiji:Ty,invoke_j:ex,invoke_ji:$y,invoke_jiiii:Py,invoke_jij:Gy,invoke_v:Sv,invoke_vi:bv,invoke_vid:Sy,invoke_viddd:Iy,invoke_vidddd:Dy,invoke_vidi:sy,invoke_vidiii:Gv,invoke_vif:Qy,invoke_vii:Ev,invoke_viid:ey,invoke_viiddidi:Uy,invoke_viiddii:fy,invoke_viidi:ty,invoke_viidii:Lv,invoke_viidiii:vy,invoke_viidiiid:gy,invoke_viidiiiii:Wv,invoke_viidiiiiidi:yy,invoke_viidiiiiiiii:Hv,invoke_viii:yv,invoke_viiid:Ov,invoke_viiidd:Fy,invoke_viiidi:Qv,invoke_viiididdddddd:_y,invoke_viiidiiiiiiii:my,invoke_viiii:Rv,invoke_viiiiddd:Ly,invoke_viiiidi:Jy,invoke_viiiifi:Ky,invoke_viiiii:wv,invoke_viiiiid:Nv,invoke_viiiiii:Cv,invoke_viiiiiii:Fv,invoke_viiiiiiii:ny,invoke_viiiiiiiii:ky,invoke_viiiiiiiiii:zy,invoke_viiiiiiiiiidddiiiiiiiii:py,invoke_viiiiiiiiiiid:kv,invoke_viiiiiiiiiiii:Yy,invoke_viiiiiiiiiiiii:Wy,invoke_viiiiiiiiiiiiii:Xy,invoke_viiiiiiiiiiiiiii:ox,invoke_viiiiiiiiiiiiiiiiii:qy,invoke_viiij:Pv,invoke_viij:tx,invoke_viijii:nx,invoke_vij:Vy,llvm_eh_typeid_for:Q_},qr=await Ot();function vv(o,c,p){var v=pt();try{return wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function yv(o,c,p,v){var M=pt();try{wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function xv(o,c){var p=pt();try{return wt(o)(c)}catch(v){if(ct(p),!(v instanceof L))throw v;St(1,0)}}function bv(o,c){var p=pt();try{wt(o)(c)}catch(v){if(ct(p),!(v instanceof L))throw v;St(1,0)}}function Sv(o){var c=pt();try{wt(o)()}catch(p){if(ct(c),!(p instanceof L))throw p;St(1,0)}}function Mv(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function wv(o,c,p,v,M,T){var F=pt();try{wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Ev(o,c,p){var v=pt();try{wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function Tv(o,c,p,v,M,T){var F=pt();try{return wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Av(o){var c=pt();try{return wt(o)()}catch(p){if(ct(c),!(p instanceof L))throw p;St(1,0)}}function Cv(o,c,p,v,M,T,F){var O=pt();try{wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function Rv(o,c,p,v,M){var T=pt();try{wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function Pv(o,c,p,v,M){var T=pt();try{wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function Iv(o,c,p,v,M){var T=pt();try{return wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function Dv(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function Fv(o,c,p,v,M,T,F,O){var H=pt();try{wt(o)(c,p,v,M,T,F,O)}catch(J){if(ct(H),!(J instanceof L))throw J;St(1,0)}}function Lv(o,c,p,v,M,T){var F=pt();try{wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Uv(o,c,p,v,M,T,F){var O=pt();try{return wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function Nv(o,c,p,v,M,T,F){var O=pt();try{wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function Ov(o,c,p,v,M){var T=pt();try{wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function kv(o,c,p,v,M,T,F,O,H,J,rt,ut,gt){var mt=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt)}catch(bt){if(ct(mt),!(bt instanceof L))throw bt;St(1,0)}}function Bv(o,c,p,v,M,T,F,O,H,J){var rt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J)}catch(ut){if(ct(rt),!(ut instanceof L))throw ut;St(1,0)}}function zv(o,c,p,v,M,T,F,O,H,J,rt,ut,gt){var mt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt)}catch(bt){if(ct(mt),!(bt instanceof L))throw bt;St(1,0)}}function Vv(o,c,p,v,M,T,F){var O=pt();try{return wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function Hv(o,c,p,v,M,T,F,O,H,J,rt,ut){var gt=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut)}catch(mt){if(ct(gt),!(mt instanceof L))throw mt;St(1,0)}}function Gv(o,c,p,v,M,T){var F=pt();try{wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Wv(o,c,p,v,M,T,F,O,H){var J=pt();try{wt(o)(c,p,v,M,T,F,O,H)}catch(rt){if(ct(J),!(rt instanceof L))throw rt;St(1,0)}}function Xv(o,c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se,Se,xe,Ve,Re,In,on){var kn=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se,Se,xe,Ve,Re,In,on)}catch(ke){if(ct(kn),!(ke instanceof L))throw ke;St(1,0)}}function qv(o,c,p,v,M,T,F,O,H,J,rt,ut){var gt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut)}catch(mt){if(ct(gt),!(mt instanceof L))throw mt;St(1,0)}}function $v(o,c,p,v,M,T,F){var O=pt();try{return wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function Yv(o,c,p,v,M,T,F,O,H,J,rt,ut){var gt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut)}catch(mt){if(ct(gt),!(mt instanceof L))throw mt;St(1,0)}}function jv(o,c,p,v,M,T){var F=pt();try{return wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Zv(o,c,p,v,M,T,F,O,H,J){var rt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J)}catch(ut){if(ct(rt),!(ut instanceof L))throw ut;St(1,0)}}function Jv(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function Kv(o,c,p){var v=pt();try{return wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function Qv(o,c,p,v,M,T){var F=pt();try{wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function ty(o,c,p,v,M){var T=pt();try{wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function ey(o,c,p,v){var M=pt();try{wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function ny(o,c,p,v,M,T,F,O,H){var J=pt();try{wt(o)(c,p,v,M,T,F,O,H)}catch(rt){if(ct(J),!(rt instanceof L))throw rt;St(1,0)}}function iy(o,c,p,v,M,T,F,O,H){var J=pt();try{return wt(o)(c,p,v,M,T,F,O,H)}catch(rt){if(ct(J),!(rt instanceof L))throw rt;St(1,0)}}function ry(o,c,p,v,M,T,F){var O=pt();try{return wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function sy(o,c,p,v){var M=pt();try{wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function oy(o,c,p,v,M){var T=pt();try{return wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function ay(o,c,p,v,M){var T=pt();try{return wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function cy(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function ly(o,c,p,v,M,T){var F=pt();try{return wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function hy(o,c){var p=pt();try{return wt(o)(c)}catch(v){if(ct(p),!(v instanceof L))throw v;St(1,0)}}function uy(o,c,p,v,M,T,F,O){var H=pt();try{return wt(o)(c,p,v,M,T,F,O)}catch(J){if(ct(H),!(J instanceof L))throw J;St(1,0)}}function fy(o,c,p,v,M,T,F){var O=pt();try{wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function dy(o,c,p,v,M,T,F,O,H,J,rt,ut){var gt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut)}catch(mt){if(ct(gt),!(mt instanceof L))throw mt;St(1,0)}}function py(o,c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se,Se,xe,Ve,Re,In,on,kn){var ke=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se,Se,xe,Ve,Re,In,on,kn)}catch(Mo){if(ct(ke),!(Mo instanceof L))throw Mo;St(1,0)}}function my(o,c,p,v,M,T,F,O,H,J,rt,ut,gt){var mt=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt)}catch(bt){if(ct(mt),!(bt instanceof L))throw bt;St(1,0)}}function gy(o,c,p,v,M,T,F,O){var H=pt();try{wt(o)(c,p,v,M,T,F,O)}catch(J){if(ct(H),!(J instanceof L))throw J;St(1,0)}}function _y(o,c,p,v,M,T,F,O,H,J,rt,ut,gt){var mt=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt)}catch(bt){if(ct(mt),!(bt instanceof L))throw bt;St(1,0)}}function vy(o,c,p,v,M,T,F){var O=pt();try{wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function yy(o,c,p,v,M,T,F,O,H,J,rt){var ut=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt)}catch(gt){if(ct(ut),!(gt instanceof L))throw gt;St(1,0)}}function xy(o,c,p,v,M,T,F,O){var H=pt();try{return wt(o)(c,p,v,M,T,F,O)}catch(J){if(ct(H),!(J instanceof L))throw J;St(1,0)}}function by(o,c,p){var v=pt();try{return wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function Sy(o,c,p){var v=pt();try{wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function My(o,c,p,v,M,T,F){var O=pt();try{return wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function wy(o,c){var p=pt();try{return wt(o)(c)}catch(v){if(ct(p),!(v instanceof L))throw v;St(1,0)}}function Ey(o,c,p,v,M,T,F,O,H,J,rt){var ut=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt)}catch(gt){if(ct(ut),!(gt instanceof L))throw gt;St(1,0)}}function Ty(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function Ay(o,c,p,v,M,T,F,O,H,J){var rt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J)}catch(ut){if(ct(rt),!(ut instanceof L))throw ut;St(1,0)}}function Cy(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function Ry(o,c,p,v,M,T){var F=pt();try{return wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Py(o,c,p,v,M){var T=pt();try{return wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;return St(1,0),0n}}function Iy(o,c,p,v,M){var T=pt();try{wt(o)(c,p,v,M)}catch(F){if(ct(T),!(F instanceof L))throw F;St(1,0)}}function Dy(o,c,p,v,M,T){var F=pt();try{wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Fy(o,c,p,v,M,T){var F=pt();try{wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Ly(o,c,p,v,M,T,F,O){var H=pt();try{wt(o)(c,p,v,M,T,F,O)}catch(J){if(ct(H),!(J instanceof L))throw J;St(1,0)}}function Uy(o,c,p,v,M,T,F,O){var H=pt();try{wt(o)(c,p,v,M,T,F,O)}catch(J){if(ct(H),!(J instanceof L))throw J;St(1,0)}}function Ny(o,c,p,v,M,T){var F=pt();try{return wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function Oy(o,c,p,v,M,T,F,O,H,J){var rt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J)}catch(ut){if(ct(rt),!(ut instanceof L))throw ut;St(1,0)}}function ky(o,c,p,v,M,T,F,O,H,J){var rt=pt();try{wt(o)(c,p,v,M,T,F,O,H,J)}catch(ut){if(ct(rt),!(ut instanceof L))throw ut;St(1,0)}}function By(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function zy(o,c,p,v,M,T,F,O,H,J,rt){var ut=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt)}catch(gt){if(ct(ut),!(gt instanceof L))throw gt;St(1,0)}}function Vy(o,c,p){var v=pt();try{wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function Hy(o,c,p,v,M,T,F,O,H,J,rt,ut,gt,mt){var bt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt,mt)}catch(se){if(ct(bt),!(se instanceof L))throw se;St(1,0)}}function Gy(o,c,p){var v=pt();try{return wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;return St(1,0),0n}}function Wy(o,c,p,v,M,T,F,O,H,J,rt,ut,gt,mt){var bt=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt,mt)}catch(se){if(ct(bt),!(se instanceof L))throw se;St(1,0)}}function Xy(o,c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt){var se=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt)}catch(Se){if(ct(se),!(Se instanceof L))throw Se;St(1,0)}}function qy(o,c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se,Se,xe,Ve){var Re=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se,Se,xe,Ve)}catch(In){if(ct(Re),!(In instanceof L))throw In;St(1,0)}}function $y(o,c){var p=pt();try{return wt(o)(c)}catch(v){if(ct(p),!(v instanceof L))throw v;return St(1,0),0n}}function Yy(o,c,p,v,M,T,F,O,H,J,rt,ut,gt){var mt=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt)}catch(bt){if(ct(mt),!(bt instanceof L))throw bt;St(1,0)}}function jy(o,c,p,v,M,T,F,O,H,J){var rt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J)}catch(ut){if(ct(rt),!(ut instanceof L))throw ut;St(1,0)}}function Zy(o,c,p){var v=pt();try{return wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function Jy(o,c,p,v,M,T,F){var O=pt();try{wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function Ky(o,c,p,v,M,T,F){var O=pt();try{wt(o)(c,p,v,M,T,F)}catch(H){if(ct(O),!(H instanceof L))throw H;St(1,0)}}function Qy(o,c,p){var v=pt();try{wt(o)(c,p)}catch(M){if(ct(v),!(M instanceof L))throw M;St(1,0)}}function tx(o,c,p,v){var M=pt();try{wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function ex(o){var c=pt();try{return wt(o)()}catch(p){if(ct(c),!(p instanceof L))throw p;return St(1,0),0n}}function nx(o,c,p,v,M,T){var F=pt();try{wt(o)(c,p,v,M,T)}catch(O){if(ct(F),!(O instanceof L))throw O;St(1,0)}}function ix(o,c,p,v,M,T,F,O,H,J,rt,ut,gt){var mt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt)}catch(bt){if(ct(mt),!(bt instanceof L))throw bt;St(1,0)}}function rx(o,c,p,v){var M=pt();try{return wt(o)(c,p,v)}catch(T){if(ct(M),!(T instanceof L))throw T;St(1,0)}}function sx(o,c,p,v,M,T,F,O,H,J,rt,ut){var gt=pt();try{return wt(o)(c,p,v,M,T,F,O,H,J,rt,ut)}catch(mt){if(ct(gt),!(mt instanceof L))throw mt;St(1,0)}}function ox(o,c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se){var Se=pt();try{wt(o)(c,p,v,M,T,F,O,H,J,rt,ut,gt,mt,bt,se)}catch(xe){if(ct(Se),!(xe instanceof L))throw xe;St(1,0)}}var Od;function ax(){Rd(),C()}function Hh(){if(ne>0){V=Hh;return}if(ax(),ht(),ne>0){V=Hh;return}function o(){I(!Od),Od=!0,e.calledRun=!0,!R&&(Dt(),Kt?.(e),e.onRuntimeInitialized?.(),W("onRuntimeInitialized"),I(!e._main,'compiled without a main, but one is present. if you added it from JS, use Module["onRuntimeInitialized"]'),fe())}e.setStatus?(e.setStatus("Running..."),setTimeout(()=>{setTimeout(()=>e.setStatus(""),1),o()},1)):o(),z()}function cx(){var o=w,c=S,p=!1;w=S=v=>{p=!0};try{Bh(0),["stdout","stderr"].forEach(v=>{var M=D.analyzePath("/dev/"+v);if(M){var T=M.object,F=T.rdev,O=de.ttys[F];O?.output?.length&&(p=!0)}})}catch{}w=o,S=c,p&&ve("stdio streams had content in them that was not flushed. you should set EXIT_RUNTIME to 1 (see the Emscripten FAQ), or make sure to emit a newline when you printf etc.")}function lx(){if(e.preInit)for(typeof e.preInit=="function"&&(e.preInit=[e.preInit]);e.preInit.length>0;)e.preInit.shift()();W("preInit")}lx(),Hh(),Vt?t=e:t=new Promise((o,c)=>{Kt=o,ee=c});for(let o of Object.keys(e))o in i||Object.defineProperty(i,o,{configurable:!0,get(){st(`Access to module property ('${o}') is no longer possible via the module constructor argument; Instead, use the result of the module constructor.`)}});return t}),Cp=r1;async function HT(){let i=await fetch(new URL("engine.wasm",import.meta.url));if(!i.ok)throw Error("Unable to load the MuJoCo engine ("+i.status+")");return await Cp({wasmBinary:new Uint8Array(await i.arrayBuffer())})}var Qp=0,Ku=1,tm=2;var Qu=1,em=2,$i=3,Mi=0,fn=1,Rn=2,lr=0,os=1,tf=2,ef=3,nf=4,nm=5,Er=100,im=101,rm=102,sm=103,om=104,am=200,cm=201,lm=202,hm=203,Hc=204,Gc=205,um=206,fm=207,dm=208,pm=209,mm=210,gm=211,_m=212,vm=213,ym=214,fl=0,dl=1,pl=2,as=3,ml=4,gl=5,_l=6,vl=7,yl=0,xm=1,bm=2,hr=0,Sm=1,Mm=2,wm=3,Em=4,Tm=5,Am=6,Cm=7;var rf=300,us=301,fs=302,xl=303,bl=304,va=306,Tr=1e3,wr=1001,Wc=1002,Un=1003,Rm=1004;var ya=1005;var Tn=1006,Sl=1007;var oi=1008;var Ai=1009,sf=1010,of=1011,no=1012,Ml=1013,Ir=1014,Ci=1015,io=1016,wl=1017,El=1018,ro=1020,af=35902,cf=35899,lf=1021,hf=1022,xn=1023,Zs=1026,so=1027,Tl=1028,Al=1029,uf=1030,Cl=1031;var Rl=1033,xa=33776,ba=33777,Sa=33778,Ma=33779,Pl=35840,Il=35841,Dl=35842,Fl=35843,Ll=36196,Ul=37492,Nl=37496,Ol=37808,kl=37809,Bl=37810,zl=37811,Vl=37812,Hl=37813,Gl=37814,Wl=37815,Xl=37816,ql=37817,$l=37818,Yl=37819,jl=37820,Zl=37821,Jl=36492,Kl=36494,Ql=36495,th=36283,eh=36284,nh=36285,ih=36286;var qo=2300,Xc=2301,Vc=2302,Nu=2400,Ou=2401,ku=2402;var Pm=3200,Im=3201;var rh=0,Dm=1,ur="",wn="srgb",cs="srgb-linear",$o="linear",Fe="srgb";var ss=7680;var Bu=519,Fm=512,Lm=513,Um=514,ff=515,Nm=516,Om=517,km=518,Bm=519,zu=35044,s1=35048;var df="300 es",bi=2e3,Yo=2001;var ar=class{addEventListener(t,e){this._listeners===void 0&&(this._listeners={});let n=this._listeners;n[t]===void 0&&(n[t]=[]),n[t].indexOf(e)===-1&&n[t].push(e)}hasEventListener(t,e){let n=this._listeners;return n===void 0?!1:n[t]!==void 0&&n[t].indexOf(e)!==-1}removeEventListener(t,e){let n=this._listeners;if(n===void 0)return;let r=n[t];if(r!==void 0){let s=r.indexOf(e);s!==-1&&r.splice(s,1)}}dispatchEvent(t){let e=this._listeners;if(e===void 0)return;let n=e[t.type];if(n!==void 0){t.target=this;let r=n.slice(0);for(let s=0,a=r.length;s<a;s++)r[s].call(this,t);t.target=null}}},_n=["00","01","02","03","04","05","06","07","08","09","0a","0b","0c","0d","0e","0f","10","11","12","13","14","15","16","17","18","19","1a","1b","1c","1d","1e","1f","20","21","22","23","24","25","26","27","28","29","2a","2b","2c","2d","2e","2f","30","31","32","33","34","35","36","37","38","39","3a","3b","3c","3d","3e","3f","40","41","42","43","44","45","46","47","48","49","4a","4b","4c","4d","4e","4f","50","51","52","53","54","55","56","57","58","59","5a","5b","5c","5d","5e","5f","60","61","62","63","64","65","66","67","68","69","6a","6b","6c","6d","6e","6f","70","71","72","73","74","75","76","77","78","79","7a","7b","7c","7d","7e","7f","80","81","82","83","84","85","86","87","88","89","8a","8b","8c","8d","8e","8f","90","91","92","93","94","95","96","97","98","99","9a","9b","9c","9d","9e","9f","a0","a1","a2","a3","a4","a5","a6","a7","a8","a9","aa","ab","ac","ad","ae","af","b0","b1","b2","b3","b4","b5","b6","b7","b8","b9","ba","bb","bc","bd","be","bf","c0","c1","c2","c3","c4","c5","c6","c7","c8","c9","ca","cb","cc","cd","ce","cf","d0","d1","d2","d3","d4","d5","d6","d7","d8","d9","da","db","dc","dd","de","df","e0","e1","e2","e3","e4","e5","e6","e7","e8","e9","ea","eb","ec","ed","ee","ef","f0","f1","f2","f3","f4","f5","f6","f7","f8","f9","fa","fb","fc","fd","fe","ff"];var uu=Math.PI/180,qc=180/Math.PI;function wa(){let i=Math.random()*4294967295|0,t=Math.random()*4294967295|0,e=Math.random()*4294967295|0,n=Math.random()*4294967295|0;return(_n[i&255]+_n[i>>8&255]+_n[i>>16&255]+_n[i>>24&255]+"-"+_n[t&255]+_n[t>>8&255]+"-"+_n[t>>16&15|64]+_n[t>>24&255]+"-"+_n[e&63|128]+_n[e>>8&255]+"-"+_n[e>>16&255]+_n[e>>24&255]+_n[n&255]+_n[n>>8&255]+_n[n>>16&255]+_n[n>>24&255]).toLowerCase()}function we(i,t,e){return Math.max(t,Math.min(e,i))}function o1(i,t){return(i%t+t)%t}function fu(i,t,e){return(1-e)*i+e*t}function ko(i,t){switch(t.constructor){case Float32Array:return i;case Uint32Array:return i/4294967295;case Uint16Array:return i/65535;case Uint8Array:return i/255;case Int32Array:return Math.max(i/2147483647,-1);case Int16Array:return Math.max(i/32767,-1);case Int8Array:return Math.max(i/127,-1);default:throw new Error("Invalid component type.")}}function Ln(i,t){switch(t.constructor){case Float32Array:return i;case Uint32Array:return Math.round(i*4294967295);case Uint16Array:return Math.round(i*65535);case Uint8Array:return Math.round(i*255);case Int32Array:return Math.round(i*2147483647);case Int16Array:return Math.round(i*32767);case Int8Array:return Math.round(i*127);default:throw new Error("Invalid component type.")}}var ge=class i{constructor(t=0,e=0){i.prototype.isVector2=!0,this.x=t,this.y=e}get width(){return this.x}set width(t){this.x=t}get height(){return this.y}set height(t){this.y=t}set(t,e){return this.x=t,this.y=e,this}setScalar(t){return this.x=t,this.y=t,this}setX(t){return this.x=t,this}setY(t){return this.y=t,this}setComponent(t,e){switch(t){case 0:this.x=e;break;case 1:this.y=e;break;default:throw new Error("index is out of range: "+t)}return this}getComponent(t){switch(t){case 0:return this.x;case 1:return this.y;default:throw new Error("index is out of range: "+t)}}clone(){return new this.constructor(this.x,this.y)}copy(t){return this.x=t.x,this.y=t.y,this}add(t){return this.x+=t.x,this.y+=t.y,this}addScalar(t){return this.x+=t,this.y+=t,this}addVectors(t,e){return this.x=t.x+e.x,this.y=t.y+e.y,this}addScaledVector(t,e){return this.x+=t.x*e,this.y+=t.y*e,this}sub(t){return this.x-=t.x,this.y-=t.y,this}subScalar(t){return this.x-=t,this.y-=t,this}subVectors(t,e){return this.x=t.x-e.x,this.y=t.y-e.y,this}multiply(t){return this.x*=t.x,this.y*=t.y,this}multiplyScalar(t){return this.x*=t,this.y*=t,this}divide(t){return this.x/=t.x,this.y/=t.y,this}divideScalar(t){return this.multiplyScalar(1/t)}applyMatrix3(t){let e=this.x,n=this.y,r=t.elements;return this.x=r[0]*e+r[3]*n+r[6],this.y=r[1]*e+r[4]*n+r[7],this}min(t){return this.x=Math.min(this.x,t.x),this.y=Math.min(this.y,t.y),this}max(t){return this.x=Math.max(this.x,t.x),this.y=Math.max(this.y,t.y),this}clamp(t,e){return this.x=we(this.x,t.x,e.x),this.y=we(this.y,t.y,e.y),this}clampScalar(t,e){return this.x=we(this.x,t,e),this.y=we(this.y,t,e),this}clampLength(t,e){let n=this.length();return this.divideScalar(n||1).multiplyScalar(we(n,t,e))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this}negate(){return this.x=-this.x,this.y=-this.y,this}dot(t){return this.x*t.x+this.y*t.y}cross(t){return this.x*t.y-this.y*t.x}lengthSq(){return this.x*this.x+this.y*this.y}length(){return Math.sqrt(this.x*this.x+this.y*this.y)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)}normalize(){return this.divideScalar(this.length()||1)}angle(){return Math.atan2(-this.y,-this.x)+Math.PI}angleTo(t){let e=Math.sqrt(this.lengthSq()*t.lengthSq());if(e===0)return Math.PI/2;let n=this.dot(t)/e;return Math.acos(we(n,-1,1))}distanceTo(t){return Math.sqrt(this.distanceToSquared(t))}distanceToSquared(t){let e=this.x-t.x,n=this.y-t.y;return e*e+n*n}manhattanDistanceTo(t){return Math.abs(this.x-t.x)+Math.abs(this.y-t.y)}setLength(t){return this.normalize().multiplyScalar(t)}lerp(t,e){return this.x+=(t.x-this.x)*e,this.y+=(t.y-this.y)*e,this}lerpVectors(t,e,n){return this.x=t.x+(e.x-t.x)*n,this.y=t.y+(e.y-t.y)*n,this}equals(t){return t.x===this.x&&t.y===this.y}fromArray(t,e=0){return this.x=t[e],this.y=t[e+1],this}toArray(t=[],e=0){return t[e]=this.x,t[e+1]=this.y,t}fromBufferAttribute(t,e){return this.x=t.getX(e),this.y=t.getY(e),this}rotateAround(t,e){let n=Math.cos(e),r=Math.sin(e),s=this.x-t.x,a=this.y-t.y;return this.x=s*n-a*r+t.x,this.y=s*r+a*n+t.y,this}random(){return this.x=Math.random(),this.y=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y}},si=class{constructor(t=0,e=0,n=0,r=1){this.isQuaternion=!0,this._x=t,this._y=e,this._z=n,this._w=r}static slerpFlat(t,e,n,r,s,a,l){let u=n[r+0],h=n[r+1],d=n[r+2],f=n[r+3],m=s[a+0],g=s[a+1],x=s[a+2],b=s[a+3];if(l===0){t[e+0]=u,t[e+1]=h,t[e+2]=d,t[e+3]=f;return}if(l===1){t[e+0]=m,t[e+1]=g,t[e+2]=x,t[e+3]=b;return}if(f!==b||u!==m||h!==g||d!==x){let y=1-l,_=u*m+h*g+d*x+f*b,E=_>=0?1:-1,w=1-_*_;if(w>Number.EPSILON){let A=Math.sqrt(w),R=Math.atan2(A,_*E);y=Math.sin(y*R)/A,l=Math.sin(l*R)/A}let S=l*E;if(u=u*y+m*S,h=h*y+g*S,d=d*y+x*S,f=f*y+b*S,y===1-l){let A=1/Math.sqrt(u*u+h*h+d*d+f*f);u*=A,h*=A,d*=A,f*=A}}t[e]=u,t[e+1]=h,t[e+2]=d,t[e+3]=f}static multiplyQuaternionsFlat(t,e,n,r,s,a){let l=n[r],u=n[r+1],h=n[r+2],d=n[r+3],f=s[a],m=s[a+1],g=s[a+2],x=s[a+3];return t[e]=l*x+d*f+u*g-h*m,t[e+1]=u*x+d*m+h*f-l*g,t[e+2]=h*x+d*g+l*m-u*f,t[e+3]=d*x-l*f-u*m-h*g,t}get x(){return this._x}set x(t){this._x=t,this._onChangeCallback()}get y(){return this._y}set y(t){this._y=t,this._onChangeCallback()}get z(){return this._z}set z(t){this._z=t,this._onChangeCallback()}get w(){return this._w}set w(t){this._w=t,this._onChangeCallback()}set(t,e,n,r){return this._x=t,this._y=e,this._z=n,this._w=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._w)}copy(t){return this._x=t.x,this._y=t.y,this._z=t.z,this._w=t.w,this._onChangeCallback(),this}setFromEuler(t,e=!0){let n=t._x,r=t._y,s=t._z,a=t._order,l=Math.cos,u=Math.sin,h=l(n/2),d=l(r/2),f=l(s/2),m=u(n/2),g=u(r/2),x=u(s/2);switch(a){case"XYZ":this._x=m*d*f+h*g*x,this._y=h*g*f-m*d*x,this._z=h*d*x+m*g*f,this._w=h*d*f-m*g*x;break;case"YXZ":this._x=m*d*f+h*g*x,this._y=h*g*f-m*d*x,this._z=h*d*x-m*g*f,this._w=h*d*f+m*g*x;break;case"ZXY":this._x=m*d*f-h*g*x,this._y=h*g*f+m*d*x,this._z=h*d*x+m*g*f,this._w=h*d*f-m*g*x;break;case"ZYX":this._x=m*d*f-h*g*x,this._y=h*g*f+m*d*x,this._z=h*d*x-m*g*f,this._w=h*d*f+m*g*x;break;case"YZX":this._x=m*d*f+h*g*x,this._y=h*g*f+m*d*x,this._z=h*d*x-m*g*f,this._w=h*d*f-m*g*x;break;case"XZY":this._x=m*d*f-h*g*x,this._y=h*g*f-m*d*x,this._z=h*d*x+m*g*f,this._w=h*d*f+m*g*x;break;default:console.warn("THREE.Quaternion: .setFromEuler() encountered an unknown order: "+a)}return e===!0&&this._onChangeCallback(),this}setFromAxisAngle(t,e){let n=e/2,r=Math.sin(n);return this._x=t.x*r,this._y=t.y*r,this._z=t.z*r,this._w=Math.cos(n),this._onChangeCallback(),this}setFromRotationMatrix(t){let e=t.elements,n=e[0],r=e[4],s=e[8],a=e[1],l=e[5],u=e[9],h=e[2],d=e[6],f=e[10],m=n+l+f;if(m>0){let g=.5/Math.sqrt(m+1);this._w=.25/g,this._x=(d-u)*g,this._y=(s-h)*g,this._z=(a-r)*g}else if(n>l&&n>f){let g=2*Math.sqrt(1+n-l-f);this._w=(d-u)/g,this._x=.25*g,this._y=(r+a)/g,this._z=(s+h)/g}else if(l>f){let g=2*Math.sqrt(1+l-n-f);this._w=(s-h)/g,this._x=(r+a)/g,this._y=.25*g,this._z=(u+d)/g}else{let g=2*Math.sqrt(1+f-n-l);this._w=(a-r)/g,this._x=(s+h)/g,this._y=(u+d)/g,this._z=.25*g}return this._onChangeCallback(),this}setFromUnitVectors(t,e){let n=t.dot(e)+1;return n<1e-8?(n=0,Math.abs(t.x)>Math.abs(t.z)?(this._x=-t.y,this._y=t.x,this._z=0,this._w=n):(this._x=0,this._y=-t.z,this._z=t.y,this._w=n)):(this._x=t.y*e.z-t.z*e.y,this._y=t.z*e.x-t.x*e.z,this._z=t.x*e.y-t.y*e.x,this._w=n),this.normalize()}angleTo(t){return 2*Math.acos(Math.abs(we(this.dot(t),-1,1)))}rotateTowards(t,e){let n=this.angleTo(t);if(n===0)return this;let r=Math.min(1,e/n);return this.slerp(t,r),this}identity(){return this.set(0,0,0,1)}invert(){return this.conjugate()}conjugate(){return this._x*=-1,this._y*=-1,this._z*=-1,this._onChangeCallback(),this}dot(t){return this._x*t._x+this._y*t._y+this._z*t._z+this._w*t._w}lengthSq(){return this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w}length(){return Math.sqrt(this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w)}normalize(){let t=this.length();return t===0?(this._x=0,this._y=0,this._z=0,this._w=1):(t=1/t,this._x=this._x*t,this._y=this._y*t,this._z=this._z*t,this._w=this._w*t),this._onChangeCallback(),this}multiply(t){return this.multiplyQuaternions(this,t)}premultiply(t){return this.multiplyQuaternions(t,this)}multiplyQuaternions(t,e){let n=t._x,r=t._y,s=t._z,a=t._w,l=e._x,u=e._y,h=e._z,d=e._w;return this._x=n*d+a*l+r*h-s*u,this._y=r*d+a*u+s*l-n*h,this._z=s*d+a*h+n*u-r*l,this._w=a*d-n*l-r*u-s*h,this._onChangeCallback(),this}slerp(t,e){if(e===0)return this;if(e===1)return this.copy(t);let n=this._x,r=this._y,s=this._z,a=this._w,l=a*t._w+n*t._x+r*t._y+s*t._z;if(l<0?(this._w=-t._w,this._x=-t._x,this._y=-t._y,this._z=-t._z,l=-l):this.copy(t),l>=1)return this._w=a,this._x=n,this._y=r,this._z=s,this;let u=1-l*l;if(u<=Number.EPSILON){let g=1-e;return this._w=g*a+e*this._w,this._x=g*n+e*this._x,this._y=g*r+e*this._y,this._z=g*s+e*this._z,this.normalize(),this}let h=Math.sqrt(u),d=Math.atan2(h,l),f=Math.sin((1-e)*d)/h,m=Math.sin(e*d)/h;return this._w=a*f+this._w*m,this._x=n*f+this._x*m,this._y=r*f+this._y*m,this._z=s*f+this._z*m,this._onChangeCallback(),this}slerpQuaternions(t,e,n){return this.copy(t).slerp(e,n)}random(){let t=2*Math.PI*Math.random(),e=2*Math.PI*Math.random(),n=Math.random(),r=Math.sqrt(1-n),s=Math.sqrt(n);return this.set(r*Math.sin(t),r*Math.cos(t),s*Math.sin(e),s*Math.cos(e))}equals(t){return t._x===this._x&&t._y===this._y&&t._z===this._z&&t._w===this._w}fromArray(t,e=0){return this._x=t[e],this._y=t[e+1],this._z=t[e+2],this._w=t[e+3],this._onChangeCallback(),this}toArray(t=[],e=0){return t[e]=this._x,t[e+1]=this._y,t[e+2]=this._z,t[e+3]=this._w,t}fromBufferAttribute(t,e){return this._x=t.getX(e),this._y=t.getY(e),this._z=t.getZ(e),this._w=t.getW(e),this._onChangeCallback(),this}toJSON(){return this.toArray()}_onChange(t){return this._onChangeCallback=t,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._w}},K=class i{constructor(t=0,e=0,n=0){i.prototype.isVector3=!0,this.x=t,this.y=e,this.z=n}set(t,e,n){return n===void 0&&(n=this.z),this.x=t,this.y=e,this.z=n,this}setScalar(t){return this.x=t,this.y=t,this.z=t,this}setX(t){return this.x=t,this}setY(t){return this.y=t,this}setZ(t){return this.z=t,this}setComponent(t,e){switch(t){case 0:this.x=e;break;case 1:this.y=e;break;case 2:this.z=e;break;default:throw new Error("index is out of range: "+t)}return this}getComponent(t){switch(t){case 0:return this.x;case 1:return this.y;case 2:return this.z;default:throw new Error("index is out of range: "+t)}}clone(){return new this.constructor(this.x,this.y,this.z)}copy(t){return this.x=t.x,this.y=t.y,this.z=t.z,this}add(t){return this.x+=t.x,this.y+=t.y,this.z+=t.z,this}addScalar(t){return this.x+=t,this.y+=t,this.z+=t,this}addVectors(t,e){return this.x=t.x+e.x,this.y=t.y+e.y,this.z=t.z+e.z,this}addScaledVector(t,e){return this.x+=t.x*e,this.y+=t.y*e,this.z+=t.z*e,this}sub(t){return this.x-=t.x,this.y-=t.y,this.z-=t.z,this}subScalar(t){return this.x-=t,this.y-=t,this.z-=t,this}subVectors(t,e){return this.x=t.x-e.x,this.y=t.y-e.y,this.z=t.z-e.z,this}multiply(t){return this.x*=t.x,this.y*=t.y,this.z*=t.z,this}multiplyScalar(t){return this.x*=t,this.y*=t,this.z*=t,this}multiplyVectors(t,e){return this.x=t.x*e.x,this.y=t.y*e.y,this.z=t.z*e.z,this}applyEuler(t){return this.applyQuaternion(Rp.setFromEuler(t))}applyAxisAngle(t,e){return this.applyQuaternion(Rp.setFromAxisAngle(t,e))}applyMatrix3(t){let e=this.x,n=this.y,r=this.z,s=t.elements;return this.x=s[0]*e+s[3]*n+s[6]*r,this.y=s[1]*e+s[4]*n+s[7]*r,this.z=s[2]*e+s[5]*n+s[8]*r,this}applyNormalMatrix(t){return this.applyMatrix3(t).normalize()}applyMatrix4(t){let e=this.x,n=this.y,r=this.z,s=t.elements,a=1/(s[3]*e+s[7]*n+s[11]*r+s[15]);return this.x=(s[0]*e+s[4]*n+s[8]*r+s[12])*a,this.y=(s[1]*e+s[5]*n+s[9]*r+s[13])*a,this.z=(s[2]*e+s[6]*n+s[10]*r+s[14])*a,this}applyQuaternion(t){let e=this.x,n=this.y,r=this.z,s=t.x,a=t.y,l=t.z,u=t.w,h=2*(a*r-l*n),d=2*(l*e-s*r),f=2*(s*n-a*e);return this.x=e+u*h+a*f-l*d,this.y=n+u*d+l*h-s*f,this.z=r+u*f+s*d-a*h,this}project(t){return this.applyMatrix4(t.matrixWorldInverse).applyMatrix4(t.projectionMatrix)}unproject(t){return this.applyMatrix4(t.projectionMatrixInverse).applyMatrix4(t.matrixWorld)}transformDirection(t){let e=this.x,n=this.y,r=this.z,s=t.elements;return this.x=s[0]*e+s[4]*n+s[8]*r,this.y=s[1]*e+s[5]*n+s[9]*r,this.z=s[2]*e+s[6]*n+s[10]*r,this.normalize()}divide(t){return this.x/=t.x,this.y/=t.y,this.z/=t.z,this}divideScalar(t){return this.multiplyScalar(1/t)}min(t){return this.x=Math.min(this.x,t.x),this.y=Math.min(this.y,t.y),this.z=Math.min(this.z,t.z),this}max(t){return this.x=Math.max(this.x,t.x),this.y=Math.max(this.y,t.y),this.z=Math.max(this.z,t.z),this}clamp(t,e){return this.x=we(this.x,t.x,e.x),this.y=we(this.y,t.y,e.y),this.z=we(this.z,t.z,e.z),this}clampScalar(t,e){return this.x=we(this.x,t,e),this.y=we(this.y,t,e),this.z=we(this.z,t,e),this}clampLength(t,e){let n=this.length();return this.divideScalar(n||1).multiplyScalar(we(n,t,e))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this}dot(t){return this.x*t.x+this.y*t.y+this.z*t.z}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)}normalize(){return this.divideScalar(this.length()||1)}setLength(t){return this.normalize().multiplyScalar(t)}lerp(t,e){return this.x+=(t.x-this.x)*e,this.y+=(t.y-this.y)*e,this.z+=(t.z-this.z)*e,this}lerpVectors(t,e,n){return this.x=t.x+(e.x-t.x)*n,this.y=t.y+(e.y-t.y)*n,this.z=t.z+(e.z-t.z)*n,this}cross(t){return this.crossVectors(this,t)}crossVectors(t,e){let n=t.x,r=t.y,s=t.z,a=e.x,l=e.y,u=e.z;return this.x=r*u-s*l,this.y=s*a-n*u,this.z=n*l-r*a,this}projectOnVector(t){let e=t.lengthSq();if(e===0)return this.set(0,0,0);let n=t.dot(this)/e;return this.copy(t).multiplyScalar(n)}projectOnPlane(t){return du.copy(this).projectOnVector(t),this.sub(du)}reflect(t){return this.sub(du.copy(t).multiplyScalar(2*this.dot(t)))}angleTo(t){let e=Math.sqrt(this.lengthSq()*t.lengthSq());if(e===0)return Math.PI/2;let n=this.dot(t)/e;return Math.acos(we(n,-1,1))}distanceTo(t){return Math.sqrt(this.distanceToSquared(t))}distanceToSquared(t){let e=this.x-t.x,n=this.y-t.y,r=this.z-t.z;return e*e+n*n+r*r}manhattanDistanceTo(t){return Math.abs(this.x-t.x)+Math.abs(this.y-t.y)+Math.abs(this.z-t.z)}setFromSpherical(t){return this.setFromSphericalCoords(t.radius,t.phi,t.theta)}setFromSphericalCoords(t,e,n){let r=Math.sin(e)*t;return this.x=r*Math.sin(n),this.y=Math.cos(e)*t,this.z=r*Math.cos(n),this}setFromCylindrical(t){return this.setFromCylindricalCoords(t.radius,t.theta,t.y)}setFromCylindricalCoords(t,e,n){return this.x=t*Math.sin(e),this.y=n,this.z=t*Math.cos(e),this}setFromMatrixPosition(t){let e=t.elements;return this.x=e[12],this.y=e[13],this.z=e[14],this}setFromMatrixScale(t){let e=this.setFromMatrixColumn(t,0).length(),n=this.setFromMatrixColumn(t,1).length(),r=this.setFromMatrixColumn(t,2).length();return this.x=e,this.y=n,this.z=r,this}setFromMatrixColumn(t,e){return this.fromArray(t.elements,e*4)}setFromMatrix3Column(t,e){return this.fromArray(t.elements,e*3)}setFromEuler(t){return this.x=t._x,this.y=t._y,this.z=t._z,this}setFromColor(t){return this.x=t.r,this.y=t.g,this.z=t.b,this}equals(t){return t.x===this.x&&t.y===this.y&&t.z===this.z}fromArray(t,e=0){return this.x=t[e],this.y=t[e+1],this.z=t[e+2],this}toArray(t=[],e=0){return t[e]=this.x,t[e+1]=this.y,t[e+2]=this.z,t}fromBufferAttribute(t,e){return this.x=t.getX(e),this.y=t.getY(e),this.z=t.getZ(e),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this}randomDirection(){let t=Math.random()*Math.PI*2,e=Math.random()*2-1,n=Math.sqrt(1-e*e);return this.x=n*Math.cos(t),this.y=e,this.z=n*Math.sin(t),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z}},du=new K,Rp=new si,me=class i{constructor(t,e,n,r,s,a,l,u,h){i.prototype.isMatrix3=!0,this.elements=[1,0,0,0,1,0,0,0,1],t!==void 0&&this.set(t,e,n,r,s,a,l,u,h)}set(t,e,n,r,s,a,l,u,h){let d=this.elements;return d[0]=t,d[1]=r,d[2]=l,d[3]=e,d[4]=s,d[5]=u,d[6]=n,d[7]=a,d[8]=h,this}identity(){return this.set(1,0,0,0,1,0,0,0,1),this}copy(t){let e=this.elements,n=t.elements;return e[0]=n[0],e[1]=n[1],e[2]=n[2],e[3]=n[3],e[4]=n[4],e[5]=n[5],e[6]=n[6],e[7]=n[7],e[8]=n[8],this}extractBasis(t,e,n){return t.setFromMatrix3Column(this,0),e.setFromMatrix3Column(this,1),n.setFromMatrix3Column(this,2),this}setFromMatrix4(t){let e=t.elements;return this.set(e[0],e[4],e[8],e[1],e[5],e[9],e[2],e[6],e[10]),this}multiply(t){return this.multiplyMatrices(this,t)}premultiply(t){return this.multiplyMatrices(t,this)}multiplyMatrices(t,e){let n=t.elements,r=e.elements,s=this.elements,a=n[0],l=n[3],u=n[6],h=n[1],d=n[4],f=n[7],m=n[2],g=n[5],x=n[8],b=r[0],y=r[3],_=r[6],E=r[1],w=r[4],S=r[7],A=r[2],R=r[5],N=r[8];return s[0]=a*b+l*E+u*A,s[3]=a*y+l*w+u*R,s[6]=a*_+l*S+u*N,s[1]=h*b+d*E+f*A,s[4]=h*y+d*w+f*R,s[7]=h*_+d*S+f*N,s[2]=m*b+g*E+x*A,s[5]=m*y+g*w+x*R,s[8]=m*_+g*S+x*N,this}multiplyScalar(t){let e=this.elements;return e[0]*=t,e[3]*=t,e[6]*=t,e[1]*=t,e[4]*=t,e[7]*=t,e[2]*=t,e[5]*=t,e[8]*=t,this}determinant(){let t=this.elements,e=t[0],n=t[1],r=t[2],s=t[3],a=t[4],l=t[5],u=t[6],h=t[7],d=t[8];return e*a*d-e*l*h-n*s*d+n*l*u+r*s*h-r*a*u}invert(){let t=this.elements,e=t[0],n=t[1],r=t[2],s=t[3],a=t[4],l=t[5],u=t[6],h=t[7],d=t[8],f=d*a-l*h,m=l*u-d*s,g=h*s-a*u,x=e*f+n*m+r*g;if(x===0)return this.set(0,0,0,0,0,0,0,0,0);let b=1/x;return t[0]=f*b,t[1]=(r*h-d*n)*b,t[2]=(l*n-r*a)*b,t[3]=m*b,t[4]=(d*e-r*u)*b,t[5]=(r*s-l*e)*b,t[6]=g*b,t[7]=(n*u-h*e)*b,t[8]=(a*e-n*s)*b,this}transpose(){let t,e=this.elements;return t=e[1],e[1]=e[3],e[3]=t,t=e[2],e[2]=e[6],e[6]=t,t=e[5],e[5]=e[7],e[7]=t,this}getNormalMatrix(t){return this.setFromMatrix4(t).invert().transpose()}transposeIntoArray(t){let e=this.elements;return t[0]=e[0],t[1]=e[3],t[2]=e[6],t[3]=e[1],t[4]=e[4],t[5]=e[7],t[6]=e[2],t[7]=e[5],t[8]=e[8],this}setUvTransform(t,e,n,r,s,a,l){let u=Math.cos(s),h=Math.sin(s);return this.set(n*u,n*h,-n*(u*a+h*l)+a+t,-r*h,r*u,-r*(-h*a+u*l)+l+e,0,0,1),this}scale(t,e){return this.premultiply(pu.makeScale(t,e)),this}rotate(t){return this.premultiply(pu.makeRotation(-t)),this}translate(t,e){return this.premultiply(pu.makeTranslation(t,e)),this}makeTranslation(t,e){return t.isVector2?this.set(1,0,t.x,0,1,t.y,0,0,1):this.set(1,0,t,0,1,e,0,0,1),this}makeRotation(t){let e=Math.cos(t),n=Math.sin(t);return this.set(e,-n,0,n,e,0,0,0,1),this}makeScale(t,e){return this.set(t,0,0,0,e,0,0,0,1),this}equals(t){let e=this.elements,n=t.elements;for(let r=0;r<9;r++)if(e[r]!==n[r])return!1;return!0}fromArray(t,e=0){for(let n=0;n<9;n++)this.elements[n]=t[n+e];return this}toArray(t=[],e=0){let n=this.elements;return t[e]=n[0],t[e+1]=n[1],t[e+2]=n[2],t[e+3]=n[3],t[e+4]=n[4],t[e+5]=n[5],t[e+6]=n[6],t[e+7]=n[7],t[e+8]=n[8],t}clone(){return new this.constructor().fromArray(this.elements)}},pu=new me;function pf(i){for(let t=i.length-1;t>=0;--t)if(i[t]>=65535)return!0;return!1}function jo(i){return document.createElementNS("http://www.w3.org/1999/xhtml",i)}function zm(){let i=jo("canvas");return i.style.display="block",i}var Pp={};function Js(i){i in Pp||(Pp[i]=!0,console.warn(i))}function Vm(i,t,e){return new Promise(function(n,r){function s(){switch(i.clientWaitSync(t,i.SYNC_FLUSH_COMMANDS_BIT,0)){case i.WAIT_FAILED:r();break;case i.TIMEOUT_EXPIRED:setTimeout(s,e);break;default:n()}}setTimeout(s,e)})}var Ip=new me().set(.4123908,.3575843,.1804808,.212639,.7151687,.0721923,.0193308,.1191948,.9505322),Dp=new me().set(3.2409699,-1.5373832,-.4986108,-.9692436,1.8759675,.0415551,.0556301,-.203977,1.0569715);function a1(){let i={enabled:!0,workingColorSpace:cs,spaces:{},convert:function(r,s,a){return this.enabled===!1||s===a||!s||!a||(this.spaces[s].transfer===Fe&&(r.r=or(r.r),r.g=or(r.g),r.b=or(r.b)),this.spaces[s].primaries!==this.spaces[a].primaries&&(r.applyMatrix3(this.spaces[s].toXYZ),r.applyMatrix3(this.spaces[a].fromXYZ)),this.spaces[a].transfer===Fe&&(r.r=js(r.r),r.g=js(r.g),r.b=js(r.b))),r},workingToColorSpace:function(r,s){return this.convert(r,this.workingColorSpace,s)},colorSpaceToWorking:function(r,s){return this.convert(r,s,this.workingColorSpace)},getPrimaries:function(r){return this.spaces[r].primaries},getTransfer:function(r){return r===ur?$o:this.spaces[r].transfer},getToneMappingMode:function(r){return this.spaces[r].outputColorSpaceConfig.toneMappingMode||"standard"},getLuminanceCoefficients:function(r,s=this.workingColorSpace){return r.fromArray(this.spaces[s].luminanceCoefficients)},define:function(r){Object.assign(this.spaces,r)},_getMatrix:function(r,s,a){return r.copy(this.spaces[s].toXYZ).multiply(this.spaces[a].fromXYZ)},_getDrawingBufferColorSpace:function(r){return this.spaces[r].outputColorSpaceConfig.drawingBufferColorSpace},_getUnpackColorSpace:function(r=this.workingColorSpace){return this.spaces[r].workingColorSpaceConfig.unpackColorSpace},fromWorkingColorSpace:function(r,s){return Js("THREE.ColorManagement: .fromWorkingColorSpace() has been renamed to .workingToColorSpace()."),i.workingToColorSpace(r,s)},toWorkingColorSpace:function(r,s){return Js("THREE.ColorManagement: .toWorkingColorSpace() has been renamed to .colorSpaceToWorking()."),i.colorSpaceToWorking(r,s)}},t=[.64,.33,.3,.6,.15,.06],e=[.2126,.7152,.0722],n=[.3127,.329];return i.define({[cs]:{primaries:t,whitePoint:n,transfer:$o,toXYZ:Ip,fromXYZ:Dp,luminanceCoefficients:e,workingColorSpaceConfig:{unpackColorSpace:wn},outputColorSpaceConfig:{drawingBufferColorSpace:wn}},[wn]:{primaries:t,whitePoint:n,transfer:Fe,toXYZ:Ip,fromXYZ:Dp,luminanceCoefficients:e,outputColorSpaceConfig:{drawingBufferColorSpace:wn}}}),i}var Te=a1();function or(i){return i<.04045?i*.0773993808:Math.pow(i*.9478672986+.0521327014,2.4)}function js(i){return i<.0031308?i*12.92:1.055*Math.pow(i,.41666)-.055}var Ns,$c=class{static getDataURL(t,e="image/png"){if(/^data:/i.test(t.src)||typeof HTMLCanvasElement>"u")return t.src;let n;if(t instanceof HTMLCanvasElement)n=t;else{Ns===void 0&&(Ns=jo("canvas")),Ns.width=t.width,Ns.height=t.height;let r=Ns.getContext("2d");t instanceof ImageData?r.putImageData(t,0,0):r.drawImage(t,0,0,t.width,t.height),n=Ns}return n.toDataURL(e)}static sRGBToLinear(t){if(typeof HTMLImageElement<"u"&&t instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&t instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&t instanceof ImageBitmap){let e=jo("canvas");e.width=t.width,e.height=t.height;let n=e.getContext("2d");n.drawImage(t,0,0,t.width,t.height);let r=n.getImageData(0,0,t.width,t.height),s=r.data;for(let a=0;a<s.length;a++)s[a]=or(s[a]/255)*255;return n.putImageData(r,0,0),e}else if(t.data){let e=t.data.slice(0);for(let n=0;n<e.length;n++)e instanceof Uint8Array||e instanceof Uint8ClampedArray?e[n]=Math.floor(or(e[n]/255)*255):e[n]=or(e[n]);return{data:e,width:t.width,height:t.height}}else return console.warn("THREE.ImageUtils.sRGBToLinear(): Unsupported image type. No color space conversion applied."),t}},c1=0,Ks=class{constructor(t=null){this.isSource=!0,Object.defineProperty(this,"id",{value:c1++}),this.uuid=wa(),this.data=t,this.dataReady=!0,this.version=0}getSize(t){let e=this.data;return typeof HTMLVideoElement<"u"&&e instanceof HTMLVideoElement?t.set(e.videoWidth,e.videoHeight,0):e instanceof VideoFrame?t.set(e.displayHeight,e.displayWidth,0):e!==null?t.set(e.width,e.height,e.depth||0):t.set(0,0,0),t}set needsUpdate(t){t===!0&&this.version++}toJSON(t){let e=t===void 0||typeof t=="string";if(!e&&t.images[this.uuid]!==void 0)return t.images[this.uuid];let n={uuid:this.uuid,url:""},r=this.data;if(r!==null){let s;if(Array.isArray(r)){s=[];for(let a=0,l=r.length;a<l;a++)r[a].isDataTexture?s.push(mu(r[a].image)):s.push(mu(r[a]))}else s=mu(r);n.url=s}return e||(t.images[this.uuid]=n),n}};function mu(i){return typeof HTMLImageElement<"u"&&i instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&i instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&i instanceof ImageBitmap?$c.getDataURL(i):i.data?{data:Array.from(i.data),width:i.width,height:i.height,type:i.data.constructor.name}:(console.warn("THREE.Texture: Unable to serialize Texture."),{})}var l1=0,gu=new K,An=class i extends ar{constructor(t=i.DEFAULT_IMAGE,e=i.DEFAULT_MAPPING,n=wr,r=wr,s=Tn,a=oi,l=xn,u=Ai,h=i.DEFAULT_ANISOTROPY,d=ur){super(),this.isTexture=!0,Object.defineProperty(this,"id",{value:l1++}),this.uuid=wa(),this.name="",this.source=new Ks(t),this.mipmaps=[],this.mapping=e,this.channel=0,this.wrapS=n,this.wrapT=r,this.magFilter=s,this.minFilter=a,this.anisotropy=h,this.format=l,this.internalFormat=null,this.type=u,this.offset=new ge(0,0),this.repeat=new ge(1,1),this.center=new ge(0,0),this.rotation=0,this.matrixAutoUpdate=!0,this.matrix=new me,this.generateMipmaps=!0,this.premultiplyAlpha=!1,this.flipY=!0,this.unpackAlignment=4,this.colorSpace=d,this.userData={},this.updateRanges=[],this.version=0,this.onUpdate=null,this.renderTarget=null,this.isRenderTargetTexture=!1,this.isArrayTexture=!!(t&&t.depth&&t.depth>1),this.pmremVersion=0}get width(){return this.source.getSize(gu).x}get height(){return this.source.getSize(gu).y}get depth(){return this.source.getSize(gu).z}get image(){return this.source.data}set image(t=null){this.source.data=t}updateMatrix(){this.matrix.setUvTransform(this.offset.x,this.offset.y,this.repeat.x,this.repeat.y,this.rotation,this.center.x,this.center.y)}addUpdateRange(t,e){this.updateRanges.push({start:t,count:e})}clearUpdateRanges(){this.updateRanges.length=0}clone(){return new this.constructor().copy(this)}copy(t){return this.name=t.name,this.source=t.source,this.mipmaps=t.mipmaps.slice(0),this.mapping=t.mapping,this.channel=t.channel,this.wrapS=t.wrapS,this.wrapT=t.wrapT,this.magFilter=t.magFilter,this.minFilter=t.minFilter,this.anisotropy=t.anisotropy,this.format=t.format,this.internalFormat=t.internalFormat,this.type=t.type,this.offset.copy(t.offset),this.repeat.copy(t.repeat),this.center.copy(t.center),this.rotation=t.rotation,this.matrixAutoUpdate=t.matrixAutoUpdate,this.matrix.copy(t.matrix),this.generateMipmaps=t.generateMipmaps,this.premultiplyAlpha=t.premultiplyAlpha,this.flipY=t.flipY,this.unpackAlignment=t.unpackAlignment,this.colorSpace=t.colorSpace,this.renderTarget=t.renderTarget,this.isRenderTargetTexture=t.isRenderTargetTexture,this.isArrayTexture=t.isArrayTexture,this.userData=JSON.parse(JSON.stringify(t.userData)),this.needsUpdate=!0,this}setValues(t){for(let e in t){let n=t[e];if(n===void 0){console.warn(`THREE.Texture.setValues(): parameter '${e}' has value of undefined.`);continue}let r=this[e];if(r===void 0){console.warn(`THREE.Texture.setValues(): property '${e}' does not exist.`);continue}r&&n&&r.isVector2&&n.isVector2||r&&n&&r.isVector3&&n.isVector3||r&&n&&r.isMatrix3&&n.isMatrix3?r.copy(n):this[e]=n}}toJSON(t){let e=t===void 0||typeof t=="string";if(!e&&t.textures[this.uuid]!==void 0)return t.textures[this.uuid];let n={metadata:{version:4.7,type:"Texture",generator:"Texture.toJSON"},uuid:this.uuid,name:this.name,image:this.source.toJSON(t).uuid,mapping:this.mapping,channel:this.channel,repeat:[this.repeat.x,this.repeat.y],offset:[this.offset.x,this.offset.y],center:[this.center.x,this.center.y],rotation:this.rotation,wrap:[this.wrapS,this.wrapT],format:this.format,internalFormat:this.internalFormat,type:this.type,colorSpace:this.colorSpace,minFilter:this.minFilter,magFilter:this.magFilter,anisotropy:this.anisotropy,flipY:this.flipY,generateMipmaps:this.generateMipmaps,premultiplyAlpha:this.premultiplyAlpha,unpackAlignment:this.unpackAlignment};return Object.keys(this.userData).length>0&&(n.userData=this.userData),e||(t.textures[this.uuid]=n),n}dispose(){this.dispatchEvent({type:"dispose"})}transformUv(t){if(this.mapping!==rf)return t;if(t.applyMatrix3(this.matrix),t.x<0||t.x>1)switch(this.wrapS){case Tr:t.x=t.x-Math.floor(t.x);break;case wr:t.x=t.x<0?0:1;break;case Wc:Math.abs(Math.floor(t.x)%2)===1?t.x=Math.ceil(t.x)-t.x:t.x=t.x-Math.floor(t.x);break}if(t.y<0||t.y>1)switch(this.wrapT){case Tr:t.y=t.y-Math.floor(t.y);break;case wr:t.y=t.y<0?0:1;break;case Wc:Math.abs(Math.floor(t.y)%2)===1?t.y=Math.ceil(t.y)-t.y:t.y=t.y-Math.floor(t.y);break}return this.flipY&&(t.y=1-t.y),t}set needsUpdate(t){t===!0&&(this.version++,this.source.needsUpdate=!0)}set needsPMREMUpdate(t){t===!0&&this.pmremVersion++}};An.DEFAULT_IMAGE=null;An.DEFAULT_MAPPING=rf;An.DEFAULT_ANISOTROPY=1;var De=class i{constructor(t=0,e=0,n=0,r=1){i.prototype.isVector4=!0,this.x=t,this.y=e,this.z=n,this.w=r}get width(){return this.z}set width(t){this.z=t}get height(){return this.w}set height(t){this.w=t}set(t,e,n,r){return this.x=t,this.y=e,this.z=n,this.w=r,this}setScalar(t){return this.x=t,this.y=t,this.z=t,this.w=t,this}setX(t){return this.x=t,this}setY(t){return this.y=t,this}setZ(t){return this.z=t,this}setW(t){return this.w=t,this}setComponent(t,e){switch(t){case 0:this.x=e;break;case 1:this.y=e;break;case 2:this.z=e;break;case 3:this.w=e;break;default:throw new Error("index is out of range: "+t)}return this}getComponent(t){switch(t){case 0:return this.x;case 1:return this.y;case 2:return this.z;case 3:return this.w;default:throw new Error("index is out of range: "+t)}}clone(){return new this.constructor(this.x,this.y,this.z,this.w)}copy(t){return this.x=t.x,this.y=t.y,this.z=t.z,this.w=t.w!==void 0?t.w:1,this}add(t){return this.x+=t.x,this.y+=t.y,this.z+=t.z,this.w+=t.w,this}addScalar(t){return this.x+=t,this.y+=t,this.z+=t,this.w+=t,this}addVectors(t,e){return this.x=t.x+e.x,this.y=t.y+e.y,this.z=t.z+e.z,this.w=t.w+e.w,this}addScaledVector(t,e){return this.x+=t.x*e,this.y+=t.y*e,this.z+=t.z*e,this.w+=t.w*e,this}sub(t){return this.x-=t.x,this.y-=t.y,this.z-=t.z,this.w-=t.w,this}subScalar(t){return this.x-=t,this.y-=t,this.z-=t,this.w-=t,this}subVectors(t,e){return this.x=t.x-e.x,this.y=t.y-e.y,this.z=t.z-e.z,this.w=t.w-e.w,this}multiply(t){return this.x*=t.x,this.y*=t.y,this.z*=t.z,this.w*=t.w,this}multiplyScalar(t){return this.x*=t,this.y*=t,this.z*=t,this.w*=t,this}applyMatrix4(t){let e=this.x,n=this.y,r=this.z,s=this.w,a=t.elements;return this.x=a[0]*e+a[4]*n+a[8]*r+a[12]*s,this.y=a[1]*e+a[5]*n+a[9]*r+a[13]*s,this.z=a[2]*e+a[6]*n+a[10]*r+a[14]*s,this.w=a[3]*e+a[7]*n+a[11]*r+a[15]*s,this}divide(t){return this.x/=t.x,this.y/=t.y,this.z/=t.z,this.w/=t.w,this}divideScalar(t){return this.multiplyScalar(1/t)}setAxisAngleFromQuaternion(t){this.w=2*Math.acos(t.w);let e=Math.sqrt(1-t.w*t.w);return e<1e-4?(this.x=1,this.y=0,this.z=0):(this.x=t.x/e,this.y=t.y/e,this.z=t.z/e),this}setAxisAngleFromRotationMatrix(t){let e,n,r,s,u=t.elements,h=u[0],d=u[4],f=u[8],m=u[1],g=u[5],x=u[9],b=u[2],y=u[6],_=u[10];if(Math.abs(d-m)<.01&&Math.abs(f-b)<.01&&Math.abs(x-y)<.01){if(Math.abs(d+m)<.1&&Math.abs(f+b)<.1&&Math.abs(x+y)<.1&&Math.abs(h+g+_-3)<.1)return this.set(1,0,0,0),this;e=Math.PI;let w=(h+1)/2,S=(g+1)/2,A=(_+1)/2,R=(d+m)/4,N=(f+b)/4,I=(x+y)/4;return w>S&&w>A?w<.01?(n=0,r=.707106781,s=.707106781):(n=Math.sqrt(w),r=R/n,s=N/n):S>A?S<.01?(n=.707106781,r=0,s=.707106781):(r=Math.sqrt(S),n=R/r,s=I/r):A<.01?(n=.707106781,r=.707106781,s=0):(s=Math.sqrt(A),n=N/s,r=I/s),this.set(n,r,s,e),this}let E=Math.sqrt((y-x)*(y-x)+(f-b)*(f-b)+(m-d)*(m-d));return Math.abs(E)<.001&&(E=1),this.x=(y-x)/E,this.y=(f-b)/E,this.z=(m-d)/E,this.w=Math.acos((h+g+_-1)/2),this}setFromMatrixPosition(t){let e=t.elements;return this.x=e[12],this.y=e[13],this.z=e[14],this.w=e[15],this}min(t){return this.x=Math.min(this.x,t.x),this.y=Math.min(this.y,t.y),this.z=Math.min(this.z,t.z),this.w=Math.min(this.w,t.w),this}max(t){return this.x=Math.max(this.x,t.x),this.y=Math.max(this.y,t.y),this.z=Math.max(this.z,t.z),this.w=Math.max(this.w,t.w),this}clamp(t,e){return this.x=we(this.x,t.x,e.x),this.y=we(this.y,t.y,e.y),this.z=we(this.z,t.z,e.z),this.w=we(this.w,t.w,e.w),this}clampScalar(t,e){return this.x=we(this.x,t,e),this.y=we(this.y,t,e),this.z=we(this.z,t,e),this.w=we(this.w,t,e),this}clampLength(t,e){let n=this.length();return this.divideScalar(n||1).multiplyScalar(we(n,t,e))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this.w=Math.floor(this.w),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this.w=Math.ceil(this.w),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this.w=Math.round(this.w),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this.w=Math.trunc(this.w),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this.w=-this.w,this}dot(t){return this.x*t.x+this.y*t.y+this.z*t.z+this.w*t.w}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)+Math.abs(this.w)}normalize(){return this.divideScalar(this.length()||1)}setLength(t){return this.normalize().multiplyScalar(t)}lerp(t,e){return this.x+=(t.x-this.x)*e,this.y+=(t.y-this.y)*e,this.z+=(t.z-this.z)*e,this.w+=(t.w-this.w)*e,this}lerpVectors(t,e,n){return this.x=t.x+(e.x-t.x)*n,this.y=t.y+(e.y-t.y)*n,this.z=t.z+(e.z-t.z)*n,this.w=t.w+(e.w-t.w)*n,this}equals(t){return t.x===this.x&&t.y===this.y&&t.z===this.z&&t.w===this.w}fromArray(t,e=0){return this.x=t[e],this.y=t[e+1],this.z=t[e+2],this.w=t[e+3],this}toArray(t=[],e=0){return t[e]=this.x,t[e+1]=this.y,t[e+2]=this.z,t[e+3]=this.w,t}fromBufferAttribute(t,e){return this.x=t.getX(e),this.y=t.getY(e),this.z=t.getZ(e),this.w=t.getW(e),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this.w=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z,yield this.w}},Yc=class extends ar{constructor(t=1,e=1,n={}){super(),n=Object.assign({generateMipmaps:!1,internalFormat:null,minFilter:Tn,depthBuffer:!0,stencilBuffer:!1,resolveDepthBuffer:!0,resolveStencilBuffer:!0,depthTexture:null,samples:0,count:1,depth:1,multiview:!1},n),this.isRenderTarget=!0,this.width=t,this.height=e,this.depth=n.depth,this.scissor=new De(0,0,t,e),this.scissorTest=!1,this.viewport=new De(0,0,t,e);let r={width:t,height:e,depth:n.depth},s=new An(r);this.textures=[];let a=n.count;for(let l=0;l<a;l++)this.textures[l]=s.clone(),this.textures[l].isRenderTargetTexture=!0,this.textures[l].renderTarget=this;this._setTextureOptions(n),this.depthBuffer=n.depthBuffer,this.stencilBuffer=n.stencilBuffer,this.resolveDepthBuffer=n.resolveDepthBuffer,this.resolveStencilBuffer=n.resolveStencilBuffer,this._depthTexture=null,this.depthTexture=n.depthTexture,this.samples=n.samples,this.multiview=n.multiview}_setTextureOptions(t={}){let e={minFilter:Tn,generateMipmaps:!1,flipY:!1,internalFormat:null};t.mapping!==void 0&&(e.mapping=t.mapping),t.wrapS!==void 0&&(e.wrapS=t.wrapS),t.wrapT!==void 0&&(e.wrapT=t.wrapT),t.wrapR!==void 0&&(e.wrapR=t.wrapR),t.magFilter!==void 0&&(e.magFilter=t.magFilter),t.minFilter!==void 0&&(e.minFilter=t.minFilter),t.format!==void 0&&(e.format=t.format),t.type!==void 0&&(e.type=t.type),t.anisotropy!==void 0&&(e.anisotropy=t.anisotropy),t.colorSpace!==void 0&&(e.colorSpace=t.colorSpace),t.flipY!==void 0&&(e.flipY=t.flipY),t.generateMipmaps!==void 0&&(e.generateMipmaps=t.generateMipmaps),t.internalFormat!==void 0&&(e.internalFormat=t.internalFormat);for(let n=0;n<this.textures.length;n++)this.textures[n].setValues(e)}get texture(){return this.textures[0]}set texture(t){this.textures[0]=t}set depthTexture(t){this._depthTexture!==null&&(this._depthTexture.renderTarget=null),t!==null&&(t.renderTarget=this),this._depthTexture=t}get depthTexture(){return this._depthTexture}setSize(t,e,n=1){if(this.width!==t||this.height!==e||this.depth!==n){this.width=t,this.height=e,this.depth=n;for(let r=0,s=this.textures.length;r<s;r++)this.textures[r].image.width=t,this.textures[r].image.height=e,this.textures[r].image.depth=n,this.textures[r].isArrayTexture=this.textures[r].image.depth>1;this.dispose()}this.viewport.set(0,0,t,e),this.scissor.set(0,0,t,e)}clone(){return new this.constructor().copy(this)}copy(t){this.width=t.width,this.height=t.height,this.depth=t.depth,this.scissor.copy(t.scissor),this.scissorTest=t.scissorTest,this.viewport.copy(t.viewport),this.textures.length=0;for(let e=0,n=t.textures.length;e<n;e++){this.textures[e]=t.textures[e].clone(),this.textures[e].isRenderTargetTexture=!0,this.textures[e].renderTarget=this;let r=Object.assign({},t.textures[e].image);this.textures[e].source=new Ks(r)}return this.depthBuffer=t.depthBuffer,this.stencilBuffer=t.stencilBuffer,this.resolveDepthBuffer=t.resolveDepthBuffer,this.resolveStencilBuffer=t.resolveStencilBuffer,t.depthTexture!==null&&(this.depthTexture=t.depthTexture.clone()),this.samples=t.samples,this}dispose(){this.dispatchEvent({type:"dispose"})}},Wi=class extends Yc{constructor(t=1,e=1,n={}){super(t,e,n),this.isWebGLRenderTarget=!0}},Zo=class extends An{constructor(t=null,e=1,n=1,r=1){super(null),this.isDataArrayTexture=!0,this.image={data:t,width:e,height:n,depth:r},this.magFilter=Un,this.minFilter=Un,this.wrapR=wr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1,this.layerUpdates=new Set}addLayerUpdate(t){this.layerUpdates.add(t)}clearLayerUpdates(){this.layerUpdates.clear()}};var jc=class extends An{constructor(t=null,e=1,n=1,r=1){super(null),this.isData3DTexture=!0,this.image={data:t,width:e,height:n,depth:r},this.magFilter=Un,this.minFilter=Un,this.wrapR=wr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var Xi=class{constructor(t=new K(1/0,1/0,1/0),e=new K(-1/0,-1/0,-1/0)){this.isBox3=!0,this.min=t,this.max=e}set(t,e){return this.min.copy(t),this.max.copy(e),this}setFromArray(t){this.makeEmpty();for(let e=0,n=t.length;e<n;e+=3)this.expandByPoint(vi.fromArray(t,e));return this}setFromBufferAttribute(t){this.makeEmpty();for(let e=0,n=t.count;e<n;e++)this.expandByPoint(vi.fromBufferAttribute(t,e));return this}setFromPoints(t){this.makeEmpty();for(let e=0,n=t.length;e<n;e++)this.expandByPoint(t[e]);return this}setFromCenterAndSize(t,e){let n=vi.copy(e).multiplyScalar(.5);return this.min.copy(t).sub(n),this.max.copy(t).add(n),this}setFromObject(t,e=!1){return this.makeEmpty(),this.expandByObject(t,e)}clone(){return new this.constructor().copy(this)}copy(t){return this.min.copy(t.min),this.max.copy(t.max),this}makeEmpty(){return this.min.x=this.min.y=this.min.z=1/0,this.max.x=this.max.y=this.max.z=-1/0,this}isEmpty(){return this.max.x<this.min.x||this.max.y<this.min.y||this.max.z<this.min.z}getCenter(t){return this.isEmpty()?t.set(0,0,0):t.addVectors(this.min,this.max).multiplyScalar(.5)}getSize(t){return this.isEmpty()?t.set(0,0,0):t.subVectors(this.max,this.min)}expandByPoint(t){return this.min.min(t),this.max.max(t),this}expandByVector(t){return this.min.sub(t),this.max.add(t),this}expandByScalar(t){return this.min.addScalar(-t),this.max.addScalar(t),this}expandByObject(t,e=!1){t.updateWorldMatrix(!1,!1);let n=t.geometry;if(n!==void 0){let s=n.getAttribute("position");if(e===!0&&s!==void 0&&t.isInstancedMesh!==!0)for(let a=0,l=s.count;a<l;a++)t.isMesh===!0?t.getVertexPosition(a,vi):vi.fromBufferAttribute(s,a),vi.applyMatrix4(t.matrixWorld),this.expandByPoint(vi);else t.boundingBox!==void 0?(t.boundingBox===null&&t.computeBoundingBox(),xc.copy(t.boundingBox)):(n.boundingBox===null&&n.computeBoundingBox(),xc.copy(n.boundingBox)),xc.applyMatrix4(t.matrixWorld),this.union(xc)}let r=t.children;for(let s=0,a=r.length;s<a;s++)this.expandByObject(r[s],e);return this}containsPoint(t){return t.x>=this.min.x&&t.x<=this.max.x&&t.y>=this.min.y&&t.y<=this.max.y&&t.z>=this.min.z&&t.z<=this.max.z}containsBox(t){return this.min.x<=t.min.x&&t.max.x<=this.max.x&&this.min.y<=t.min.y&&t.max.y<=this.max.y&&this.min.z<=t.min.z&&t.max.z<=this.max.z}getParameter(t,e){return e.set((t.x-this.min.x)/(this.max.x-this.min.x),(t.y-this.min.y)/(this.max.y-this.min.y),(t.z-this.min.z)/(this.max.z-this.min.z))}intersectsBox(t){return t.max.x>=this.min.x&&t.min.x<=this.max.x&&t.max.y>=this.min.y&&t.min.y<=this.max.y&&t.max.z>=this.min.z&&t.min.z<=this.max.z}intersectsSphere(t){return this.clampPoint(t.center,vi),vi.distanceToSquared(t.center)<=t.radius*t.radius}intersectsPlane(t){let e,n;return t.normal.x>0?(e=t.normal.x*this.min.x,n=t.normal.x*this.max.x):(e=t.normal.x*this.max.x,n=t.normal.x*this.min.x),t.normal.y>0?(e+=t.normal.y*this.min.y,n+=t.normal.y*this.max.y):(e+=t.normal.y*this.max.y,n+=t.normal.y*this.min.y),t.normal.z>0?(e+=t.normal.z*this.min.z,n+=t.normal.z*this.max.z):(e+=t.normal.z*this.max.z,n+=t.normal.z*this.min.z),e<=-t.constant&&n>=-t.constant}intersectsTriangle(t){if(this.isEmpty())return!1;this.getCenter(Bo),bc.subVectors(this.max,Bo),Os.subVectors(t.a,Bo),ks.subVectors(t.b,Bo),Bs.subVectors(t.c,Bo),_r.subVectors(ks,Os),vr.subVectors(Bs,ks),es.subVectors(Os,Bs);let e=[0,-_r.z,_r.y,0,-vr.z,vr.y,0,-es.z,es.y,_r.z,0,-_r.x,vr.z,0,-vr.x,es.z,0,-es.x,-_r.y,_r.x,0,-vr.y,vr.x,0,-es.y,es.x,0];return!_u(e,Os,ks,Bs,bc)||(e=[1,0,0,0,1,0,0,0,1],!_u(e,Os,ks,Bs,bc))?!1:(Sc.crossVectors(_r,vr),e=[Sc.x,Sc.y,Sc.z],_u(e,Os,ks,Bs,bc))}clampPoint(t,e){return e.copy(t).clamp(this.min,this.max)}distanceToPoint(t){return this.clampPoint(t,vi).distanceTo(t)}getBoundingSphere(t){return this.isEmpty()?t.makeEmpty():(this.getCenter(t.center),t.radius=this.getSize(vi).length()*.5),t}intersect(t){return this.min.max(t.min),this.max.min(t.max),this.isEmpty()&&this.makeEmpty(),this}union(t){return this.min.min(t.min),this.max.max(t.max),this}applyMatrix4(t){return this.isEmpty()?this:(er[0].set(this.min.x,this.min.y,this.min.z).applyMatrix4(t),er[1].set(this.min.x,this.min.y,this.max.z).applyMatrix4(t),er[2].set(this.min.x,this.max.y,this.min.z).applyMatrix4(t),er[3].set(this.min.x,this.max.y,this.max.z).applyMatrix4(t),er[4].set(this.max.x,this.min.y,this.min.z).applyMatrix4(t),er[5].set(this.max.x,this.min.y,this.max.z).applyMatrix4(t),er[6].set(this.max.x,this.max.y,this.min.z).applyMatrix4(t),er[7].set(this.max.x,this.max.y,this.max.z).applyMatrix4(t),this.setFromPoints(er),this)}translate(t){return this.min.add(t),this.max.add(t),this}equals(t){return t.min.equals(this.min)&&t.max.equals(this.max)}toJSON(){return{min:this.min.toArray(),max:this.max.toArray()}}fromJSON(t){return this.min.fromArray(t.min),this.max.fromArray(t.max),this}},er=[new K,new K,new K,new K,new K,new K,new K,new K],vi=new K,xc=new Xi,Os=new K,ks=new K,Bs=new K,_r=new K,vr=new K,es=new K,Bo=new K,bc=new K,Sc=new K,ns=new K;function _u(i,t,e,n,r){for(let s=0,a=i.length-3;s<=a;s+=3){ns.fromArray(i,s);let l=r.x*Math.abs(ns.x)+r.y*Math.abs(ns.y)+r.z*Math.abs(ns.z),u=t.dot(ns),h=e.dot(ns),d=n.dot(ns);if(Math.max(-Math.max(u,h,d),Math.min(u,h,d))>l)return!1}return!0}var h1=new Xi,zo=new K,vu=new K,cr=class{constructor(t=new K,e=-1){this.isSphere=!0,this.center=t,this.radius=e}set(t,e){return this.center.copy(t),this.radius=e,this}setFromPoints(t,e){let n=this.center;e!==void 0?n.copy(e):h1.setFromPoints(t).getCenter(n);let r=0;for(let s=0,a=t.length;s<a;s++)r=Math.max(r,n.distanceToSquared(t[s]));return this.radius=Math.sqrt(r),this}copy(t){return this.center.copy(t.center),this.radius=t.radius,this}isEmpty(){return this.radius<0}makeEmpty(){return this.center.set(0,0,0),this.radius=-1,this}containsPoint(t){return t.distanceToSquared(this.center)<=this.radius*this.radius}distanceToPoint(t){return t.distanceTo(this.center)-this.radius}intersectsSphere(t){let e=this.radius+t.radius;return t.center.distanceToSquared(this.center)<=e*e}intersectsBox(t){return t.intersectsSphere(this)}intersectsPlane(t){return Math.abs(t.distanceToPoint(this.center))<=this.radius}clampPoint(t,e){let n=this.center.distanceToSquared(t);return e.copy(t),n>this.radius*this.radius&&(e.sub(this.center).normalize(),e.multiplyScalar(this.radius).add(this.center)),e}getBoundingBox(t){return this.isEmpty()?(t.makeEmpty(),t):(t.set(this.center,this.center),t.expandByScalar(this.radius),t)}applyMatrix4(t){return this.center.applyMatrix4(t),this.radius=this.radius*t.getMaxScaleOnAxis(),this}translate(t){return this.center.add(t),this}expandByPoint(t){if(this.isEmpty())return this.center.copy(t),this.radius=0,this;zo.subVectors(t,this.center);let e=zo.lengthSq();if(e>this.radius*this.radius){let n=Math.sqrt(e),r=(n-this.radius)*.5;this.center.addScaledVector(zo,r/n),this.radius+=r}return this}union(t){return t.isEmpty()?this:this.isEmpty()?(this.copy(t),this):(this.center.equals(t.center)===!0?this.radius=Math.max(this.radius,t.radius):(vu.subVectors(t.center,this.center).setLength(t.radius),this.expandByPoint(zo.copy(t.center).add(vu)),this.expandByPoint(zo.copy(t.center).sub(vu))),this)}equals(t){return t.center.equals(this.center)&&t.radius===this.radius}clone(){return new this.constructor().copy(this)}toJSON(){return{radius:this.radius,center:this.center.toArray()}}fromJSON(t){return this.radius=t.radius,this.center.fromArray(t.center),this}},nr=new K,yu=new K,Mc=new K,yr=new K,xu=new K,wc=new K,bu=new K,Jo=class{constructor(t=new K,e=new K(0,0,-1)){this.origin=t,this.direction=e}set(t,e){return this.origin.copy(t),this.direction.copy(e),this}copy(t){return this.origin.copy(t.origin),this.direction.copy(t.direction),this}at(t,e){return e.copy(this.origin).addScaledVector(this.direction,t)}lookAt(t){return this.direction.copy(t).sub(this.origin).normalize(),this}recast(t){return this.origin.copy(this.at(t,nr)),this}closestPointToPoint(t,e){e.subVectors(t,this.origin);let n=e.dot(this.direction);return n<0?e.copy(this.origin):e.copy(this.origin).addScaledVector(this.direction,n)}distanceToPoint(t){return Math.sqrt(this.distanceSqToPoint(t))}distanceSqToPoint(t){let e=nr.subVectors(t,this.origin).dot(this.direction);return e<0?this.origin.distanceToSquared(t):(nr.copy(this.origin).addScaledVector(this.direction,e),nr.distanceToSquared(t))}distanceSqToSegment(t,e,n,r){yu.copy(t).add(e).multiplyScalar(.5),Mc.copy(e).sub(t).normalize(),yr.copy(this.origin).sub(yu);let s=t.distanceTo(e)*.5,a=-this.direction.dot(Mc),l=yr.dot(this.direction),u=-yr.dot(Mc),h=yr.lengthSq(),d=Math.abs(1-a*a),f,m,g,x;if(d>0)if(f=a*u-l,m=a*l-u,x=s*d,f>=0)if(m>=-x)if(m<=x){let b=1/d;f*=b,m*=b,g=f*(f+a*m+2*l)+m*(a*f+m+2*u)+h}else m=s,f=Math.max(0,-(a*m+l)),g=-f*f+m*(m+2*u)+h;else m=-s,f=Math.max(0,-(a*m+l)),g=-f*f+m*(m+2*u)+h;else m<=-x?(f=Math.max(0,-(-a*s+l)),m=f>0?-s:Math.min(Math.max(-s,-u),s),g=-f*f+m*(m+2*u)+h):m<=x?(f=0,m=Math.min(Math.max(-s,-u),s),g=m*(m+2*u)+h):(f=Math.max(0,-(a*s+l)),m=f>0?s:Math.min(Math.max(-s,-u),s),g=-f*f+m*(m+2*u)+h);else m=a>0?-s:s,f=Math.max(0,-(a*m+l)),g=-f*f+m*(m+2*u)+h;return n&&n.copy(this.origin).addScaledVector(this.direction,f),r&&r.copy(yu).addScaledVector(Mc,m),g}intersectSphere(t,e){nr.subVectors(t.center,this.origin);let n=nr.dot(this.direction),r=nr.dot(nr)-n*n,s=t.radius*t.radius;if(r>s)return null;let a=Math.sqrt(s-r),l=n-a,u=n+a;return u<0?null:l<0?this.at(u,e):this.at(l,e)}intersectsSphere(t){return t.radius<0?!1:this.distanceSqToPoint(t.center)<=t.radius*t.radius}distanceToPlane(t){let e=t.normal.dot(this.direction);if(e===0)return t.distanceToPoint(this.origin)===0?0:null;let n=-(this.origin.dot(t.normal)+t.constant)/e;return n>=0?n:null}intersectPlane(t,e){let n=this.distanceToPlane(t);return n===null?null:this.at(n,e)}intersectsPlane(t){let e=t.distanceToPoint(this.origin);return e===0||t.normal.dot(this.direction)*e<0}intersectBox(t,e){let n,r,s,a,l,u,h=1/this.direction.x,d=1/this.direction.y,f=1/this.direction.z,m=this.origin;return h>=0?(n=(t.min.x-m.x)*h,r=(t.max.x-m.x)*h):(n=(t.max.x-m.x)*h,r=(t.min.x-m.x)*h),d>=0?(s=(t.min.y-m.y)*d,a=(t.max.y-m.y)*d):(s=(t.max.y-m.y)*d,a=(t.min.y-m.y)*d),n>a||s>r||((s>n||isNaN(n))&&(n=s),(a<r||isNaN(r))&&(r=a),f>=0?(l=(t.min.z-m.z)*f,u=(t.max.z-m.z)*f):(l=(t.max.z-m.z)*f,u=(t.min.z-m.z)*f),n>u||l>r)||((l>n||n!==n)&&(n=l),(u<r||r!==r)&&(r=u),r<0)?null:this.at(n>=0?n:r,e)}intersectsBox(t){return this.intersectBox(t,nr)!==null}intersectTriangle(t,e,n,r,s){xu.subVectors(e,t),wc.subVectors(n,t),bu.crossVectors(xu,wc);let a=this.direction.dot(bu),l;if(a>0){if(r)return null;l=1}else if(a<0)l=-1,a=-a;else return null;yr.subVectors(this.origin,t);let u=l*this.direction.dot(wc.crossVectors(yr,wc));if(u<0)return null;let h=l*this.direction.dot(xu.cross(yr));if(h<0||u+h>a)return null;let d=-l*yr.dot(bu);return d<0?null:this.at(d/a,s)}applyMatrix4(t){return this.origin.applyMatrix4(t),this.direction.transformDirection(t),this}equals(t){return t.origin.equals(this.origin)&&t.direction.equals(this.direction)}clone(){return new this.constructor().copy(this)}},Le=class i{constructor(t,e,n,r,s,a,l,u,h,d,f,m,g,x,b,y){i.prototype.isMatrix4=!0,this.elements=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],t!==void 0&&this.set(t,e,n,r,s,a,l,u,h,d,f,m,g,x,b,y)}set(t,e,n,r,s,a,l,u,h,d,f,m,g,x,b,y){let _=this.elements;return _[0]=t,_[4]=e,_[8]=n,_[12]=r,_[1]=s,_[5]=a,_[9]=l,_[13]=u,_[2]=h,_[6]=d,_[10]=f,_[14]=m,_[3]=g,_[7]=x,_[11]=b,_[15]=y,this}identity(){return this.set(1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1),this}clone(){return new i().fromArray(this.elements)}copy(t){let e=this.elements,n=t.elements;return e[0]=n[0],e[1]=n[1],e[2]=n[2],e[3]=n[3],e[4]=n[4],e[5]=n[5],e[6]=n[6],e[7]=n[7],e[8]=n[8],e[9]=n[9],e[10]=n[10],e[11]=n[11],e[12]=n[12],e[13]=n[13],e[14]=n[14],e[15]=n[15],this}copyPosition(t){let e=this.elements,n=t.elements;return e[12]=n[12],e[13]=n[13],e[14]=n[14],this}setFromMatrix3(t){let e=t.elements;return this.set(e[0],e[3],e[6],0,e[1],e[4],e[7],0,e[2],e[5],e[8],0,0,0,0,1),this}extractBasis(t,e,n){return t.setFromMatrixColumn(this,0),e.setFromMatrixColumn(this,1),n.setFromMatrixColumn(this,2),this}makeBasis(t,e,n){return this.set(t.x,e.x,n.x,0,t.y,e.y,n.y,0,t.z,e.z,n.z,0,0,0,0,1),this}extractRotation(t){let e=this.elements,n=t.elements,r=1/zs.setFromMatrixColumn(t,0).length(),s=1/zs.setFromMatrixColumn(t,1).length(),a=1/zs.setFromMatrixColumn(t,2).length();return e[0]=n[0]*r,e[1]=n[1]*r,e[2]=n[2]*r,e[3]=0,e[4]=n[4]*s,e[5]=n[5]*s,e[6]=n[6]*s,e[7]=0,e[8]=n[8]*a,e[9]=n[9]*a,e[10]=n[10]*a,e[11]=0,e[12]=0,e[13]=0,e[14]=0,e[15]=1,this}makeRotationFromEuler(t){let e=this.elements,n=t.x,r=t.y,s=t.z,a=Math.cos(n),l=Math.sin(n),u=Math.cos(r),h=Math.sin(r),d=Math.cos(s),f=Math.sin(s);if(t.order==="XYZ"){let m=a*d,g=a*f,x=l*d,b=l*f;e[0]=u*d,e[4]=-u*f,e[8]=h,e[1]=g+x*h,e[5]=m-b*h,e[9]=-l*u,e[2]=b-m*h,e[6]=x+g*h,e[10]=a*u}else if(t.order==="YXZ"){let m=u*d,g=u*f,x=h*d,b=h*f;e[0]=m+b*l,e[4]=x*l-g,e[8]=a*h,e[1]=a*f,e[5]=a*d,e[9]=-l,e[2]=g*l-x,e[6]=b+m*l,e[10]=a*u}else if(t.order==="ZXY"){let m=u*d,g=u*f,x=h*d,b=h*f;e[0]=m-b*l,e[4]=-a*f,e[8]=x+g*l,e[1]=g+x*l,e[5]=a*d,e[9]=b-m*l,e[2]=-a*h,e[6]=l,e[10]=a*u}else if(t.order==="ZYX"){let m=a*d,g=a*f,x=l*d,b=l*f;e[0]=u*d,e[4]=x*h-g,e[8]=m*h+b,e[1]=u*f,e[5]=b*h+m,e[9]=g*h-x,e[2]=-h,e[6]=l*u,e[10]=a*u}else if(t.order==="YZX"){let m=a*u,g=a*h,x=l*u,b=l*h;e[0]=u*d,e[4]=b-m*f,e[8]=x*f+g,e[1]=f,e[5]=a*d,e[9]=-l*d,e[2]=-h*d,e[6]=g*f+x,e[10]=m-b*f}else if(t.order==="XZY"){let m=a*u,g=a*h,x=l*u,b=l*h;e[0]=u*d,e[4]=-f,e[8]=h*d,e[1]=m*f+b,e[5]=a*d,e[9]=g*f-x,e[2]=x*f-g,e[6]=l*d,e[10]=b*f+m}return e[3]=0,e[7]=0,e[11]=0,e[12]=0,e[13]=0,e[14]=0,e[15]=1,this}makeRotationFromQuaternion(t){return this.compose(u1,t,f1)}lookAt(t,e,n){let r=this.elements;return Xn.subVectors(t,e),Xn.lengthSq()===0&&(Xn.z=1),Xn.normalize(),xr.crossVectors(n,Xn),xr.lengthSq()===0&&(Math.abs(n.z)===1?Xn.x+=1e-4:Xn.z+=1e-4,Xn.normalize(),xr.crossVectors(n,Xn)),xr.normalize(),Ec.crossVectors(Xn,xr),r[0]=xr.x,r[4]=Ec.x,r[8]=Xn.x,r[1]=xr.y,r[5]=Ec.y,r[9]=Xn.y,r[2]=xr.z,r[6]=Ec.z,r[10]=Xn.z,this}multiply(t){return this.multiplyMatrices(this,t)}premultiply(t){return this.multiplyMatrices(t,this)}multiplyMatrices(t,e){let n=t.elements,r=e.elements,s=this.elements,a=n[0],l=n[4],u=n[8],h=n[12],d=n[1],f=n[5],m=n[9],g=n[13],x=n[2],b=n[6],y=n[10],_=n[14],E=n[3],w=n[7],S=n[11],A=n[15],R=r[0],N=r[4],I=r[8],P=r[12],C=r[1],z=r[5],L=r[9],X=r[13],B=r[2],q=r[6],W=r[10],$=r[14],G=r[3],j=r[7],nt=r[11],_t=r[15];return s[0]=a*R+l*C+u*B+h*G,s[4]=a*N+l*z+u*q+h*j,s[8]=a*I+l*L+u*W+h*nt,s[12]=a*P+l*X+u*$+h*_t,s[1]=d*R+f*C+m*B+g*G,s[5]=d*N+f*z+m*q+g*j,s[9]=d*I+f*L+m*W+g*nt,s[13]=d*P+f*X+m*$+g*_t,s[2]=x*R+b*C+y*B+_*G,s[6]=x*N+b*z+y*q+_*j,s[10]=x*I+b*L+y*W+_*nt,s[14]=x*P+b*X+y*$+_*_t,s[3]=E*R+w*C+S*B+A*G,s[7]=E*N+w*z+S*q+A*j,s[11]=E*I+w*L+S*W+A*nt,s[15]=E*P+w*X+S*$+A*_t,this}multiplyScalar(t){let e=this.elements;return e[0]*=t,e[4]*=t,e[8]*=t,e[12]*=t,e[1]*=t,e[5]*=t,e[9]*=t,e[13]*=t,e[2]*=t,e[6]*=t,e[10]*=t,e[14]*=t,e[3]*=t,e[7]*=t,e[11]*=t,e[15]*=t,this}determinant(){let t=this.elements,e=t[0],n=t[4],r=t[8],s=t[12],a=t[1],l=t[5],u=t[9],h=t[13],d=t[2],f=t[6],m=t[10],g=t[14],x=t[3],b=t[7],y=t[11],_=t[15];return x*(+s*u*f-r*h*f-s*l*m+n*h*m+r*l*g-n*u*g)+b*(+e*u*g-e*h*m+s*a*m-r*a*g+r*h*d-s*u*d)+y*(+e*h*f-e*l*g-s*a*f+n*a*g+s*l*d-n*h*d)+_*(-r*l*d-e*u*f+e*l*m+r*a*f-n*a*m+n*u*d)}transpose(){let t=this.elements,e;return e=t[1],t[1]=t[4],t[4]=e,e=t[2],t[2]=t[8],t[8]=e,e=t[6],t[6]=t[9],t[9]=e,e=t[3],t[3]=t[12],t[12]=e,e=t[7],t[7]=t[13],t[13]=e,e=t[11],t[11]=t[14],t[14]=e,this}setPosition(t,e,n){let r=this.elements;return t.isVector3?(r[12]=t.x,r[13]=t.y,r[14]=t.z):(r[12]=t,r[13]=e,r[14]=n),this}invert(){let t=this.elements,e=t[0],n=t[1],r=t[2],s=t[3],a=t[4],l=t[5],u=t[6],h=t[7],d=t[8],f=t[9],m=t[10],g=t[11],x=t[12],b=t[13],y=t[14],_=t[15],E=f*y*h-b*m*h+b*u*g-l*y*g-f*u*_+l*m*_,w=x*m*h-d*y*h-x*u*g+a*y*g+d*u*_-a*m*_,S=d*b*h-x*f*h+x*l*g-a*b*g-d*l*_+a*f*_,A=x*f*u-d*b*u-x*l*m+a*b*m+d*l*y-a*f*y,R=e*E+n*w+r*S+s*A;if(R===0)return this.set(0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0);let N=1/R;return t[0]=E*N,t[1]=(b*m*s-f*y*s-b*r*g+n*y*g+f*r*_-n*m*_)*N,t[2]=(l*y*s-b*u*s+b*r*h-n*y*h-l*r*_+n*u*_)*N,t[3]=(f*u*s-l*m*s-f*r*h+n*m*h+l*r*g-n*u*g)*N,t[4]=w*N,t[5]=(d*y*s-x*m*s+x*r*g-e*y*g-d*r*_+e*m*_)*N,t[6]=(x*u*s-a*y*s-x*r*h+e*y*h+a*r*_-e*u*_)*N,t[7]=(a*m*s-d*u*s+d*r*h-e*m*h-a*r*g+e*u*g)*N,t[8]=S*N,t[9]=(x*f*s-d*b*s-x*n*g+e*b*g+d*n*_-e*f*_)*N,t[10]=(a*b*s-x*l*s+x*n*h-e*b*h-a*n*_+e*l*_)*N,t[11]=(d*l*s-a*f*s-d*n*h+e*f*h+a*n*g-e*l*g)*N,t[12]=A*N,t[13]=(d*b*r-x*f*r+x*n*m-e*b*m-d*n*y+e*f*y)*N,t[14]=(x*l*r-a*b*r-x*n*u+e*b*u+a*n*y-e*l*y)*N,t[15]=(a*f*r-d*l*r+d*n*u-e*f*u-a*n*m+e*l*m)*N,this}scale(t){let e=this.elements,n=t.x,r=t.y,s=t.z;return e[0]*=n,e[4]*=r,e[8]*=s,e[1]*=n,e[5]*=r,e[9]*=s,e[2]*=n,e[6]*=r,e[10]*=s,e[3]*=n,e[7]*=r,e[11]*=s,this}getMaxScaleOnAxis(){let t=this.elements,e=t[0]*t[0]+t[1]*t[1]+t[2]*t[2],n=t[4]*t[4]+t[5]*t[5]+t[6]*t[6],r=t[8]*t[8]+t[9]*t[9]+t[10]*t[10];return Math.sqrt(Math.max(e,n,r))}makeTranslation(t,e,n){return t.isVector3?this.set(1,0,0,t.x,0,1,0,t.y,0,0,1,t.z,0,0,0,1):this.set(1,0,0,t,0,1,0,e,0,0,1,n,0,0,0,1),this}makeRotationX(t){let e=Math.cos(t),n=Math.sin(t);return this.set(1,0,0,0,0,e,-n,0,0,n,e,0,0,0,0,1),this}makeRotationY(t){let e=Math.cos(t),n=Math.sin(t);return this.set(e,0,n,0,0,1,0,0,-n,0,e,0,0,0,0,1),this}makeRotationZ(t){let e=Math.cos(t),n=Math.sin(t);return this.set(e,-n,0,0,n,e,0,0,0,0,1,0,0,0,0,1),this}makeRotationAxis(t,e){let n=Math.cos(e),r=Math.sin(e),s=1-n,a=t.x,l=t.y,u=t.z,h=s*a,d=s*l;return this.set(h*a+n,h*l-r*u,h*u+r*l,0,h*l+r*u,d*l+n,d*u-r*a,0,h*u-r*l,d*u+r*a,s*u*u+n,0,0,0,0,1),this}makeScale(t,e,n){return this.set(t,0,0,0,0,e,0,0,0,0,n,0,0,0,0,1),this}makeShear(t,e,n,r,s,a){return this.set(1,n,s,0,t,1,a,0,e,r,1,0,0,0,0,1),this}compose(t,e,n){let r=this.elements,s=e._x,a=e._y,l=e._z,u=e._w,h=s+s,d=a+a,f=l+l,m=s*h,g=s*d,x=s*f,b=a*d,y=a*f,_=l*f,E=u*h,w=u*d,S=u*f,A=n.x,R=n.y,N=n.z;return r[0]=(1-(b+_))*A,r[1]=(g+S)*A,r[2]=(x-w)*A,r[3]=0,r[4]=(g-S)*R,r[5]=(1-(m+_))*R,r[6]=(y+E)*R,r[7]=0,r[8]=(x+w)*N,r[9]=(y-E)*N,r[10]=(1-(m+b))*N,r[11]=0,r[12]=t.x,r[13]=t.y,r[14]=t.z,r[15]=1,this}decompose(t,e,n){let r=this.elements,s=zs.set(r[0],r[1],r[2]).length(),a=zs.set(r[4],r[5],r[6]).length(),l=zs.set(r[8],r[9],r[10]).length();this.determinant()<0&&(s=-s),t.x=r[12],t.y=r[13],t.z=r[14],yi.copy(this);let h=1/s,d=1/a,f=1/l;return yi.elements[0]*=h,yi.elements[1]*=h,yi.elements[2]*=h,yi.elements[4]*=d,yi.elements[5]*=d,yi.elements[6]*=d,yi.elements[8]*=f,yi.elements[9]*=f,yi.elements[10]*=f,e.setFromRotationMatrix(yi),n.x=s,n.y=a,n.z=l,this}makePerspective(t,e,n,r,s,a,l=bi,u=!1){let h=this.elements,d=2*s/(e-t),f=2*s/(n-r),m=(e+t)/(e-t),g=(n+r)/(n-r),x,b;if(u)x=s/(a-s),b=a*s/(a-s);else if(l===bi)x=-(a+s)/(a-s),b=-2*a*s/(a-s);else if(l===Yo)x=-a/(a-s),b=-a*s/(a-s);else throw new Error("THREE.Matrix4.makePerspective(): Invalid coordinate system: "+l);return h[0]=d,h[4]=0,h[8]=m,h[12]=0,h[1]=0,h[5]=f,h[9]=g,h[13]=0,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=-1,h[15]=0,this}makeOrthographic(t,e,n,r,s,a,l=bi,u=!1){let h=this.elements,d=2/(e-t),f=2/(n-r),m=-(e+t)/(e-t),g=-(n+r)/(n-r),x,b;if(u)x=1/(a-s),b=a/(a-s);else if(l===bi)x=-2/(a-s),b=-(a+s)/(a-s);else if(l===Yo)x=-1/(a-s),b=-s/(a-s);else throw new Error("THREE.Matrix4.makeOrthographic(): Invalid coordinate system: "+l);return h[0]=d,h[4]=0,h[8]=0,h[12]=m,h[1]=0,h[5]=f,h[9]=0,h[13]=g,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=0,h[15]=1,this}equals(t){let e=this.elements,n=t.elements;for(let r=0;r<16;r++)if(e[r]!==n[r])return!1;return!0}fromArray(t,e=0){for(let n=0;n<16;n++)this.elements[n]=t[n+e];return this}toArray(t=[],e=0){let n=this.elements;return t[e]=n[0],t[e+1]=n[1],t[e+2]=n[2],t[e+3]=n[3],t[e+4]=n[4],t[e+5]=n[5],t[e+6]=n[6],t[e+7]=n[7],t[e+8]=n[8],t[e+9]=n[9],t[e+10]=n[10],t[e+11]=n[11],t[e+12]=n[12],t[e+13]=n[13],t[e+14]=n[14],t[e+15]=n[15],t}},zs=new K,yi=new Le,u1=new K(0,0,0),f1=new K(1,1,1),xr=new K,Ec=new K,Xn=new K,Fp=new Le,Lp=new si,Cn=class i{constructor(t=0,e=0,n=0,r=i.DEFAULT_ORDER){this.isEuler=!0,this._x=t,this._y=e,this._z=n,this._order=r}get x(){return this._x}set x(t){this._x=t,this._onChangeCallback()}get y(){return this._y}set y(t){this._y=t,this._onChangeCallback()}get z(){return this._z}set z(t){this._z=t,this._onChangeCallback()}get order(){return this._order}set order(t){this._order=t,this._onChangeCallback()}set(t,e,n,r=this._order){return this._x=t,this._y=e,this._z=n,this._order=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._order)}copy(t){return this._x=t._x,this._y=t._y,this._z=t._z,this._order=t._order,this._onChangeCallback(),this}setFromRotationMatrix(t,e=this._order,n=!0){let r=t.elements,s=r[0],a=r[4],l=r[8],u=r[1],h=r[5],d=r[9],f=r[2],m=r[6],g=r[10];switch(e){case"XYZ":this._y=Math.asin(we(l,-1,1)),Math.abs(l)<.9999999?(this._x=Math.atan2(-d,g),this._z=Math.atan2(-a,s)):(this._x=Math.atan2(m,h),this._z=0);break;case"YXZ":this._x=Math.asin(-we(d,-1,1)),Math.abs(d)<.9999999?(this._y=Math.atan2(l,g),this._z=Math.atan2(u,h)):(this._y=Math.atan2(-f,s),this._z=0);break;case"ZXY":this._x=Math.asin(we(m,-1,1)),Math.abs(m)<.9999999?(this._y=Math.atan2(-f,g),this._z=Math.atan2(-a,h)):(this._y=0,this._z=Math.atan2(u,s));break;case"ZYX":this._y=Math.asin(-we(f,-1,1)),Math.abs(f)<.9999999?(this._x=Math.atan2(m,g),this._z=Math.atan2(u,s)):(this._x=0,this._z=Math.atan2(-a,h));break;case"YZX":this._z=Math.asin(we(u,-1,1)),Math.abs(u)<.9999999?(this._x=Math.atan2(-d,h),this._y=Math.atan2(-f,s)):(this._x=0,this._y=Math.atan2(l,g));break;case"XZY":this._z=Math.asin(-we(a,-1,1)),Math.abs(a)<.9999999?(this._x=Math.atan2(m,h),this._y=Math.atan2(l,s)):(this._x=Math.atan2(-d,g),this._y=0);break;default:console.warn("THREE.Euler: .setFromRotationMatrix() encountered an unknown order: "+e)}return this._order=e,n===!0&&this._onChangeCallback(),this}setFromQuaternion(t,e,n){return Fp.makeRotationFromQuaternion(t),this.setFromRotationMatrix(Fp,e,n)}setFromVector3(t,e=this._order){return this.set(t.x,t.y,t.z,e)}reorder(t){return Lp.setFromEuler(this),this.setFromQuaternion(Lp,t)}equals(t){return t._x===this._x&&t._y===this._y&&t._z===this._z&&t._order===this._order}fromArray(t){return this._x=t[0],this._y=t[1],this._z=t[2],t[3]!==void 0&&(this._order=t[3]),this._onChangeCallback(),this}toArray(t=[],e=0){return t[e]=this._x,t[e+1]=this._y,t[e+2]=this._z,t[e+3]=this._order,t}_onChange(t){return this._onChangeCallback=t,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._order}};Cn.DEFAULT_ORDER="XYZ";var Ko=class{constructor(){this.mask=1}set(t){this.mask=(1<<t|0)>>>0}enable(t){this.mask|=1<<t|0}enableAll(){this.mask=-1}toggle(t){this.mask^=1<<t|0}disable(t){this.mask&=~(1<<t|0)}disableAll(){this.mask=0}test(t){return(this.mask&t.mask)!==0}isEnabled(t){return(this.mask&(1<<t|0))!==0}},d1=0,Up=new K,Vs=new si,ir=new Le,Tc=new K,Vo=new K,p1=new K,m1=new si,Np=new K(1,0,0),Op=new K(0,1,0),kp=new K(0,0,1),Bp={type:"added"},g1={type:"removed"},Hs={type:"childadded",child:null},Su={type:"childremoved",child:null},un=class i extends ar{constructor(){super(),this.isObject3D=!0,Object.defineProperty(this,"id",{value:d1++}),this.uuid=wa(),this.name="",this.type="Object3D",this.parent=null,this.children=[],this.up=i.DEFAULT_UP.clone();let t=new K,e=new Cn,n=new si,r=new K(1,1,1);function s(){n.setFromEuler(e,!1)}function a(){e.setFromQuaternion(n,void 0,!1)}e._onChange(s),n._onChange(a),Object.defineProperties(this,{position:{configurable:!0,enumerable:!0,value:t},rotation:{configurable:!0,enumerable:!0,value:e},quaternion:{configurable:!0,enumerable:!0,value:n},scale:{configurable:!0,enumerable:!0,value:r},modelViewMatrix:{value:new Le},normalMatrix:{value:new me}}),this.matrix=new Le,this.matrixWorld=new Le,this.matrixAutoUpdate=i.DEFAULT_MATRIX_AUTO_UPDATE,this.matrixWorldAutoUpdate=i.DEFAULT_MATRIX_WORLD_AUTO_UPDATE,this.matrixWorldNeedsUpdate=!1,this.layers=new Ko,this.visible=!0,this.castShadow=!1,this.receiveShadow=!1,this.frustumCulled=!0,this.renderOrder=0,this.animations=[],this.customDepthMaterial=void 0,this.customDistanceMaterial=void 0,this.userData={}}onBeforeShadow(){}onAfterShadow(){}onBeforeRender(){}onAfterRender(){}applyMatrix4(t){this.matrixAutoUpdate&&this.updateMatrix(),this.matrix.premultiply(t),this.matrix.decompose(this.position,this.quaternion,this.scale)}applyQuaternion(t){return this.quaternion.premultiply(t),this}setRotationFromAxisAngle(t,e){this.quaternion.setFromAxisAngle(t,e)}setRotationFromEuler(t){this.quaternion.setFromEuler(t,!0)}setRotationFromMatrix(t){this.quaternion.setFromRotationMatrix(t)}setRotationFromQuaternion(t){this.quaternion.copy(t)}rotateOnAxis(t,e){return Vs.setFromAxisAngle(t,e),this.quaternion.multiply(Vs),this}rotateOnWorldAxis(t,e){return Vs.setFromAxisAngle(t,e),this.quaternion.premultiply(Vs),this}rotateX(t){return this.rotateOnAxis(Np,t)}rotateY(t){return this.rotateOnAxis(Op,t)}rotateZ(t){return this.rotateOnAxis(kp,t)}translateOnAxis(t,e){return Up.copy(t).applyQuaternion(this.quaternion),this.position.add(Up.multiplyScalar(e)),this}translateX(t){return this.translateOnAxis(Np,t)}translateY(t){return this.translateOnAxis(Op,t)}translateZ(t){return this.translateOnAxis(kp,t)}localToWorld(t){return this.updateWorldMatrix(!0,!1),t.applyMatrix4(this.matrixWorld)}worldToLocal(t){return this.updateWorldMatrix(!0,!1),t.applyMatrix4(ir.copy(this.matrixWorld).invert())}lookAt(t,e,n){t.isVector3?Tc.copy(t):Tc.set(t,e,n);let r=this.parent;this.updateWorldMatrix(!0,!1),Vo.setFromMatrixPosition(this.matrixWorld),this.isCamera||this.isLight?ir.lookAt(Vo,Tc,this.up):ir.lookAt(Tc,Vo,this.up),this.quaternion.setFromRotationMatrix(ir),r&&(ir.extractRotation(r.matrixWorld),Vs.setFromRotationMatrix(ir),this.quaternion.premultiply(Vs.invert()))}add(t){if(arguments.length>1){for(let e=0;e<arguments.length;e++)this.add(arguments[e]);return this}return t===this?(console.error("THREE.Object3D.add: object can't be added as a child of itself.",t),this):(t&&t.isObject3D?(t.removeFromParent(),t.parent=this,this.children.push(t),t.dispatchEvent(Bp),Hs.child=t,this.dispatchEvent(Hs),Hs.child=null):console.error("THREE.Object3D.add: object not an instance of THREE.Object3D.",t),this)}remove(t){if(arguments.length>1){for(let n=0;n<arguments.length;n++)this.remove(arguments[n]);return this}let e=this.children.indexOf(t);return e!==-1&&(t.parent=null,this.children.splice(e,1),t.dispatchEvent(g1),Su.child=t,this.dispatchEvent(Su),Su.child=null),this}removeFromParent(){let t=this.parent;return t!==null&&t.remove(this),this}clear(){return this.remove(...this.children)}attach(t){return this.updateWorldMatrix(!0,!1),ir.copy(this.matrixWorld).invert(),t.parent!==null&&(t.parent.updateWorldMatrix(!0,!1),ir.multiply(t.parent.matrixWorld)),t.applyMatrix4(ir),t.removeFromParent(),t.parent=this,this.children.push(t),t.updateWorldMatrix(!1,!0),t.dispatchEvent(Bp),Hs.child=t,this.dispatchEvent(Hs),Hs.child=null,this}getObjectById(t){return this.getObjectByProperty("id",t)}getObjectByName(t){return this.getObjectByProperty("name",t)}getObjectByProperty(t,e){if(this[t]===e)return this;for(let n=0,r=this.children.length;n<r;n++){let a=this.children[n].getObjectByProperty(t,e);if(a!==void 0)return a}}getObjectsByProperty(t,e,n=[]){this[t]===e&&n.push(this);let r=this.children;for(let s=0,a=r.length;s<a;s++)r[s].getObjectsByProperty(t,e,n);return n}getWorldPosition(t){return this.updateWorldMatrix(!0,!1),t.setFromMatrixPosition(this.matrixWorld)}getWorldQuaternion(t){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(Vo,t,p1),t}getWorldScale(t){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(Vo,m1,t),t}getWorldDirection(t){this.updateWorldMatrix(!0,!1);let e=this.matrixWorld.elements;return t.set(e[8],e[9],e[10]).normalize()}raycast(){}traverse(t){t(this);let e=this.children;for(let n=0,r=e.length;n<r;n++)e[n].traverse(t)}traverseVisible(t){if(this.visible===!1)return;t(this);let e=this.children;for(let n=0,r=e.length;n<r;n++)e[n].traverseVisible(t)}traverseAncestors(t){let e=this.parent;e!==null&&(t(e),e.traverseAncestors(t))}updateMatrix(){this.matrix.compose(this.position,this.quaternion,this.scale),this.matrixWorldNeedsUpdate=!0}updateMatrixWorld(t){this.matrixAutoUpdate&&this.updateMatrix(),(this.matrixWorldNeedsUpdate||t)&&(this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),this.matrixWorldNeedsUpdate=!1,t=!0);let e=this.children;for(let n=0,r=e.length;n<r;n++)e[n].updateMatrixWorld(t)}updateWorldMatrix(t,e){let n=this.parent;if(t===!0&&n!==null&&n.updateWorldMatrix(!0,!1),this.matrixAutoUpdate&&this.updateMatrix(),this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),e===!0){let r=this.children;for(let s=0,a=r.length;s<a;s++)r[s].updateWorldMatrix(!1,!0)}}toJSON(t){let e=t===void 0||typeof t=="string",n={};e&&(t={geometries:{},materials:{},textures:{},images:{},shapes:{},skeletons:{},animations:{},nodes:{}},n.metadata={version:4.7,type:"Object",generator:"Object3D.toJSON"});let r={};r.uuid=this.uuid,r.type=this.type,this.name!==""&&(r.name=this.name),this.castShadow===!0&&(r.castShadow=!0),this.receiveShadow===!0&&(r.receiveShadow=!0),this.visible===!1&&(r.visible=!1),this.frustumCulled===!1&&(r.frustumCulled=!1),this.renderOrder!==0&&(r.renderOrder=this.renderOrder),Object.keys(this.userData).length>0&&(r.userData=this.userData),r.layers=this.layers.mask,r.matrix=this.matrix.toArray(),r.up=this.up.toArray(),this.matrixAutoUpdate===!1&&(r.matrixAutoUpdate=!1),this.isInstancedMesh&&(r.type="InstancedMesh",r.count=this.count,r.instanceMatrix=this.instanceMatrix.toJSON(),this.instanceColor!==null&&(r.instanceColor=this.instanceColor.toJSON())),this.isBatchedMesh&&(r.type="BatchedMesh",r.perObjectFrustumCulled=this.perObjectFrustumCulled,r.sortObjects=this.sortObjects,r.drawRanges=this._drawRanges,r.reservedRanges=this._reservedRanges,r.geometryInfo=this._geometryInfo.map(l=>({...l,boundingBox:l.boundingBox?l.boundingBox.toJSON():void 0,boundingSphere:l.boundingSphere?l.boundingSphere.toJSON():void 0})),r.instanceInfo=this._instanceInfo.map(l=>({...l})),r.availableInstanceIds=this._availableInstanceIds.slice(),r.availableGeometryIds=this._availableGeometryIds.slice(),r.nextIndexStart=this._nextIndexStart,r.nextVertexStart=this._nextVertexStart,r.geometryCount=this._geometryCount,r.maxInstanceCount=this._maxInstanceCount,r.maxVertexCount=this._maxVertexCount,r.maxIndexCount=this._maxIndexCount,r.geometryInitialized=this._geometryInitialized,r.matricesTexture=this._matricesTexture.toJSON(t),r.indirectTexture=this._indirectTexture.toJSON(t),this._colorsTexture!==null&&(r.colorsTexture=this._colorsTexture.toJSON(t)),this.boundingSphere!==null&&(r.boundingSphere=this.boundingSphere.toJSON()),this.boundingBox!==null&&(r.boundingBox=this.boundingBox.toJSON()));function s(l,u){return l[u.uuid]===void 0&&(l[u.uuid]=u.toJSON(t)),u.uuid}if(this.isScene)this.background&&(this.background.isColor?r.background=this.background.toJSON():this.background.isTexture&&(r.background=this.background.toJSON(t).uuid)),this.environment&&this.environment.isTexture&&this.environment.isRenderTargetTexture!==!0&&(r.environment=this.environment.toJSON(t).uuid);else if(this.isMesh||this.isLine||this.isPoints){r.geometry=s(t.geometries,this.geometry);let l=this.geometry.parameters;if(l!==void 0&&l.shapes!==void 0){let u=l.shapes;if(Array.isArray(u))for(let h=0,d=u.length;h<d;h++){let f=u[h];s(t.shapes,f)}else s(t.shapes,u)}}if(this.isSkinnedMesh&&(r.bindMode=this.bindMode,r.bindMatrix=this.bindMatrix.toArray(),this.skeleton!==void 0&&(s(t.skeletons,this.skeleton),r.skeleton=this.skeleton.uuid)),this.material!==void 0)if(Array.isArray(this.material)){let l=[];for(let u=0,h=this.material.length;u<h;u++)l.push(s(t.materials,this.material[u]));r.material=l}else r.material=s(t.materials,this.material);if(this.children.length>0){r.children=[];for(let l=0;l<this.children.length;l++)r.children.push(this.children[l].toJSON(t).object)}if(this.animations.length>0){r.animations=[];for(let l=0;l<this.animations.length;l++){let u=this.animations[l];r.animations.push(s(t.animations,u))}}if(e){let l=a(t.geometries),u=a(t.materials),h=a(t.textures),d=a(t.images),f=a(t.shapes),m=a(t.skeletons),g=a(t.animations),x=a(t.nodes);l.length>0&&(n.geometries=l),u.length>0&&(n.materials=u),h.length>0&&(n.textures=h),d.length>0&&(n.images=d),f.length>0&&(n.shapes=f),m.length>0&&(n.skeletons=m),g.length>0&&(n.animations=g),x.length>0&&(n.nodes=x)}return n.object=r,n;function a(l){let u=[];for(let h in l){let d=l[h];delete d.metadata,u.push(d)}return u}}clone(t){return new this.constructor().copy(this,t)}copy(t,e=!0){if(this.name=t.name,this.up.copy(t.up),this.position.copy(t.position),this.rotation.order=t.rotation.order,this.quaternion.copy(t.quaternion),this.scale.copy(t.scale),this.matrix.copy(t.matrix),this.matrixWorld.copy(t.matrixWorld),this.matrixAutoUpdate=t.matrixAutoUpdate,this.matrixWorldAutoUpdate=t.matrixWorldAutoUpdate,this.matrixWorldNeedsUpdate=t.matrixWorldNeedsUpdate,this.layers.mask=t.layers.mask,this.visible=t.visible,this.castShadow=t.castShadow,this.receiveShadow=t.receiveShadow,this.frustumCulled=t.frustumCulled,this.renderOrder=t.renderOrder,this.animations=t.animations.slice(),this.userData=JSON.parse(JSON.stringify(t.userData)),e===!0)for(let n=0;n<t.children.length;n++){let r=t.children[n];this.add(r.clone())}return this}};un.DEFAULT_UP=new K(0,1,0);un.DEFAULT_MATRIX_AUTO_UPDATE=!0;un.DEFAULT_MATRIX_WORLD_AUTO_UPDATE=!0;var xi=new K,rr=new K,Mu=new K,sr=new K,Gs=new K,Ws=new K,zp=new K,wu=new K,Eu=new K,Tu=new K,Au=new De,Cu=new De,Ru=new De,Mr=class i{constructor(t=new K,e=new K,n=new K){this.a=t,this.b=e,this.c=n}static getNormal(t,e,n,r){r.subVectors(n,e),xi.subVectors(t,e),r.cross(xi);let s=r.lengthSq();return s>0?r.multiplyScalar(1/Math.sqrt(s)):r.set(0,0,0)}static getBarycoord(t,e,n,r,s){xi.subVectors(r,e),rr.subVectors(n,e),Mu.subVectors(t,e);let a=xi.dot(xi),l=xi.dot(rr),u=xi.dot(Mu),h=rr.dot(rr),d=rr.dot(Mu),f=a*h-l*l;if(f===0)return s.set(0,0,0),null;let m=1/f,g=(h*u-l*d)*m,x=(a*d-l*u)*m;return s.set(1-g-x,x,g)}static containsPoint(t,e,n,r){return this.getBarycoord(t,e,n,r,sr)===null?!1:sr.x>=0&&sr.y>=0&&sr.x+sr.y<=1}static getInterpolation(t,e,n,r,s,a,l,u){return this.getBarycoord(t,e,n,r,sr)===null?(u.x=0,u.y=0,"z"in u&&(u.z=0),"w"in u&&(u.w=0),null):(u.setScalar(0),u.addScaledVector(s,sr.x),u.addScaledVector(a,sr.y),u.addScaledVector(l,sr.z),u)}static getInterpolatedAttribute(t,e,n,r,s,a){return Au.setScalar(0),Cu.setScalar(0),Ru.setScalar(0),Au.fromBufferAttribute(t,e),Cu.fromBufferAttribute(t,n),Ru.fromBufferAttribute(t,r),a.setScalar(0),a.addScaledVector(Au,s.x),a.addScaledVector(Cu,s.y),a.addScaledVector(Ru,s.z),a}static isFrontFacing(t,e,n,r){return xi.subVectors(n,e),rr.subVectors(t,e),xi.cross(rr).dot(r)<0}set(t,e,n){return this.a.copy(t),this.b.copy(e),this.c.copy(n),this}setFromPointsAndIndices(t,e,n,r){return this.a.copy(t[e]),this.b.copy(t[n]),this.c.copy(t[r]),this}setFromAttributeAndIndices(t,e,n,r){return this.a.fromBufferAttribute(t,e),this.b.fromBufferAttribute(t,n),this.c.fromBufferAttribute(t,r),this}clone(){return new this.constructor().copy(this)}copy(t){return this.a.copy(t.a),this.b.copy(t.b),this.c.copy(t.c),this}getArea(){return xi.subVectors(this.c,this.b),rr.subVectors(this.a,this.b),xi.cross(rr).length()*.5}getMidpoint(t){return t.addVectors(this.a,this.b).add(this.c).multiplyScalar(1/3)}getNormal(t){return i.getNormal(this.a,this.b,this.c,t)}getPlane(t){return t.setFromCoplanarPoints(this.a,this.b,this.c)}getBarycoord(t,e){return i.getBarycoord(t,this.a,this.b,this.c,e)}getInterpolation(t,e,n,r,s){return i.getInterpolation(t,this.a,this.b,this.c,e,n,r,s)}containsPoint(t){return i.containsPoint(t,this.a,this.b,this.c)}isFrontFacing(t){return i.isFrontFacing(this.a,this.b,this.c,t)}intersectsBox(t){return t.intersectsTriangle(this)}closestPointToPoint(t,e){let n=this.a,r=this.b,s=this.c,a,l;Gs.subVectors(r,n),Ws.subVectors(s,n),wu.subVectors(t,n);let u=Gs.dot(wu),h=Ws.dot(wu);if(u<=0&&h<=0)return e.copy(n);Eu.subVectors(t,r);let d=Gs.dot(Eu),f=Ws.dot(Eu);if(d>=0&&f<=d)return e.copy(r);let m=u*f-d*h;if(m<=0&&u>=0&&d<=0)return a=u/(u-d),e.copy(n).addScaledVector(Gs,a);Tu.subVectors(t,s);let g=Gs.dot(Tu),x=Ws.dot(Tu);if(x>=0&&g<=x)return e.copy(s);let b=g*h-u*x;if(b<=0&&h>=0&&x<=0)return l=h/(h-x),e.copy(n).addScaledVector(Ws,l);let y=d*x-g*f;if(y<=0&&f-d>=0&&g-x>=0)return zp.subVectors(s,r),l=(f-d)/(f-d+(g-x)),e.copy(r).addScaledVector(zp,l);let _=1/(y+b+m);return a=b*_,l=m*_,e.copy(n).addScaledVector(Gs,a).addScaledVector(Ws,l)}equals(t){return t.a.equals(this.a)&&t.b.equals(this.b)&&t.c.equals(this.c)}},Hm={aliceblue:15792383,antiquewhite:16444375,aqua:65535,aquamarine:8388564,azure:15794175,beige:16119260,bisque:16770244,black:0,blanchedalmond:16772045,blue:255,blueviolet:9055202,brown:10824234,burlywood:14596231,cadetblue:6266528,chartreuse:8388352,chocolate:13789470,coral:16744272,cornflowerblue:6591981,cornsilk:16775388,crimson:14423100,cyan:65535,darkblue:139,darkcyan:35723,darkgoldenrod:12092939,darkgray:11119017,darkgreen:25600,darkgrey:11119017,darkkhaki:12433259,darkmagenta:9109643,darkolivegreen:5597999,darkorange:16747520,darkorchid:10040012,darkred:9109504,darksalmon:15308410,darkseagreen:9419919,darkslateblue:4734347,darkslategray:3100495,darkslategrey:3100495,darkturquoise:52945,darkviolet:9699539,deeppink:16716947,deepskyblue:49151,dimgray:6908265,dimgrey:6908265,dodgerblue:2003199,firebrick:11674146,floralwhite:16775920,forestgreen:2263842,fuchsia:16711935,gainsboro:14474460,ghostwhite:16316671,gold:16766720,goldenrod:14329120,gray:8421504,green:32768,greenyellow:11403055,grey:8421504,honeydew:15794160,hotpink:16738740,indianred:13458524,indigo:4915330,ivory:16777200,khaki:15787660,lavender:15132410,lavenderblush:16773365,lawngreen:8190976,lemonchiffon:16775885,lightblue:11393254,lightcoral:15761536,lightcyan:14745599,lightgoldenrodyellow:16448210,lightgray:13882323,lightgreen:9498256,lightgrey:13882323,lightpink:16758465,lightsalmon:16752762,lightseagreen:2142890,lightskyblue:8900346,lightslategray:7833753,lightslategrey:7833753,lightsteelblue:11584734,lightyellow:16777184,lime:65280,limegreen:3329330,linen:16445670,magenta:16711935,maroon:8388608,mediumaquamarine:6737322,mediumblue:205,mediumorchid:12211667,mediumpurple:9662683,mediumseagreen:3978097,mediumslateblue:8087790,mediumspringgreen:64154,mediumturquoise:4772300,mediumvioletred:13047173,midnightblue:1644912,mintcream:16121850,mistyrose:16770273,moccasin:16770229,navajowhite:16768685,navy:128,oldlace:16643558,olive:8421376,olivedrab:7048739,orange:16753920,orangered:16729344,orchid:14315734,palegoldenrod:15657130,palegreen:10025880,paleturquoise:11529966,palevioletred:14381203,papayawhip:16773077,peachpuff:16767673,peru:13468991,pink:16761035,plum:14524637,powderblue:11591910,purple:8388736,rebeccapurple:6697881,red:16711680,rosybrown:12357519,royalblue:4286945,saddlebrown:9127187,salmon:16416882,sandybrown:16032864,seagreen:3050327,seashell:16774638,sienna:10506797,silver:12632256,skyblue:8900331,slateblue:6970061,slategray:7372944,slategrey:7372944,snow:16775930,springgreen:65407,steelblue:4620980,tan:13808780,teal:32896,thistle:14204888,tomato:16737095,turquoise:4251856,violet:15631086,wheat:16113331,white:16777215,whitesmoke:16119285,yellow:16776960,yellowgreen:10145074},br={h:0,s:0,l:0},Ac={h:0,s:0,l:0};function Pu(i,t,e){return e<0&&(e+=1),e>1&&(e-=1),e<1/6?i+(t-i)*6*e:e<1/2?t:e<2/3?i+(t-i)*6*(2/3-e):i}var $t=class{constructor(t,e,n){return this.isColor=!0,this.r=1,this.g=1,this.b=1,this.set(t,e,n)}set(t,e,n){if(e===void 0&&n===void 0){let r=t;r&&r.isColor?this.copy(r):typeof r=="number"?this.setHex(r):typeof r=="string"&&this.setStyle(r)}else this.setRGB(t,e,n);return this}setScalar(t){return this.r=t,this.g=t,this.b=t,this}setHex(t,e=wn){return t=Math.floor(t),this.r=(t>>16&255)/255,this.g=(t>>8&255)/255,this.b=(t&255)/255,Te.colorSpaceToWorking(this,e),this}setRGB(t,e,n,r=Te.workingColorSpace){return this.r=t,this.g=e,this.b=n,Te.colorSpaceToWorking(this,r),this}setHSL(t,e,n,r=Te.workingColorSpace){if(t=o1(t,1),e=we(e,0,1),n=we(n,0,1),e===0)this.r=this.g=this.b=n;else{let s=n<=.5?n*(1+e):n+e-n*e,a=2*n-s;this.r=Pu(a,s,t+1/3),this.g=Pu(a,s,t),this.b=Pu(a,s,t-1/3)}return Te.colorSpaceToWorking(this,r),this}setStyle(t,e=wn){function n(s){s!==void 0&&parseFloat(s)<1&&console.warn("THREE.Color: Alpha component of "+t+" will be ignored.")}let r;if(r=/^(\w+)\(([^\)]*)\)/.exec(t)){let s,a=r[1],l=r[2];switch(a){case"rgb":case"rgba":if(s=/^\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setRGB(Math.min(255,parseInt(s[1],10))/255,Math.min(255,parseInt(s[2],10))/255,Math.min(255,parseInt(s[3],10))/255,e);if(s=/^\s*(\d+)\%\s*,\s*(\d+)\%\s*,\s*(\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setRGB(Math.min(100,parseInt(s[1],10))/100,Math.min(100,parseInt(s[2],10))/100,Math.min(100,parseInt(s[3],10))/100,e);break;case"hsl":case"hsla":if(s=/^\s*(\d*\.?\d+)\s*,\s*(\d*\.?\d+)\%\s*,\s*(\d*\.?\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setHSL(parseFloat(s[1])/360,parseFloat(s[2])/100,parseFloat(s[3])/100,e);break;default:console.warn("THREE.Color: Unknown color model "+t)}}else if(r=/^\#([A-Fa-f\d]+)$/.exec(t)){let s=r[1],a=s.length;if(a===3)return this.setRGB(parseInt(s.charAt(0),16)/15,parseInt(s.charAt(1),16)/15,parseInt(s.charAt(2),16)/15,e);if(a===6)return this.setHex(parseInt(s,16),e);console.warn("THREE.Color: Invalid hex color "+t)}else if(t&&t.length>0)return this.setColorName(t,e);return this}setColorName(t,e=wn){let n=Hm[t.toLowerCase()];return n!==void 0?this.setHex(n,e):console.warn("THREE.Color: Unknown color "+t),this}clone(){return new this.constructor(this.r,this.g,this.b)}copy(t){return this.r=t.r,this.g=t.g,this.b=t.b,this}copySRGBToLinear(t){return this.r=or(t.r),this.g=or(t.g),this.b=or(t.b),this}copyLinearToSRGB(t){return this.r=js(t.r),this.g=js(t.g),this.b=js(t.b),this}convertSRGBToLinear(){return this.copySRGBToLinear(this),this}convertLinearToSRGB(){return this.copyLinearToSRGB(this),this}getHex(t=wn){return Te.workingToColorSpace(vn.copy(this),t),Math.round(we(vn.r*255,0,255))*65536+Math.round(we(vn.g*255,0,255))*256+Math.round(we(vn.b*255,0,255))}getHexString(t=wn){return("000000"+this.getHex(t).toString(16)).slice(-6)}getHSL(t,e=Te.workingColorSpace){Te.workingToColorSpace(vn.copy(this),e);let n=vn.r,r=vn.g,s=vn.b,a=Math.max(n,r,s),l=Math.min(n,r,s),u,h,d=(l+a)/2;if(l===a)u=0,h=0;else{let f=a-l;switch(h=d<=.5?f/(a+l):f/(2-a-l),a){case n:u=(r-s)/f+(r<s?6:0);break;case r:u=(s-n)/f+2;break;case s:u=(n-r)/f+4;break}u/=6}return t.h=u,t.s=h,t.l=d,t}getRGB(t,e=Te.workingColorSpace){return Te.workingToColorSpace(vn.copy(this),e),t.r=vn.r,t.g=vn.g,t.b=vn.b,t}getStyle(t=wn){Te.workingToColorSpace(vn.copy(this),t);let e=vn.r,n=vn.g,r=vn.b;return t!==wn?`color(${t} ${e.toFixed(3)} ${n.toFixed(3)} ${r.toFixed(3)})`:`rgb(${Math.round(e*255)},${Math.round(n*255)},${Math.round(r*255)})`}offsetHSL(t,e,n){return this.getHSL(br),this.setHSL(br.h+t,br.s+e,br.l+n)}add(t){return this.r+=t.r,this.g+=t.g,this.b+=t.b,this}addColors(t,e){return this.r=t.r+e.r,this.g=t.g+e.g,this.b=t.b+e.b,this}addScalar(t){return this.r+=t,this.g+=t,this.b+=t,this}sub(t){return this.r=Math.max(0,this.r-t.r),this.g=Math.max(0,this.g-t.g),this.b=Math.max(0,this.b-t.b),this}multiply(t){return this.r*=t.r,this.g*=t.g,this.b*=t.b,this}multiplyScalar(t){return this.r*=t,this.g*=t,this.b*=t,this}lerp(t,e){return this.r+=(t.r-this.r)*e,this.g+=(t.g-this.g)*e,this.b+=(t.b-this.b)*e,this}lerpColors(t,e,n){return this.r=t.r+(e.r-t.r)*n,this.g=t.g+(e.g-t.g)*n,this.b=t.b+(e.b-t.b)*n,this}lerpHSL(t,e){this.getHSL(br),t.getHSL(Ac);let n=fu(br.h,Ac.h,e),r=fu(br.s,Ac.s,e),s=fu(br.l,Ac.l,e);return this.setHSL(n,r,s),this}setFromVector3(t){return this.r=t.x,this.g=t.y,this.b=t.z,this}applyMatrix3(t){let e=this.r,n=this.g,r=this.b,s=t.elements;return this.r=s[0]*e+s[3]*n+s[6]*r,this.g=s[1]*e+s[4]*n+s[7]*r,this.b=s[2]*e+s[5]*n+s[8]*r,this}equals(t){return t.r===this.r&&t.g===this.g&&t.b===this.b}fromArray(t,e=0){return this.r=t[e],this.g=t[e+1],this.b=t[e+2],this}toArray(t=[],e=0){return t[e]=this.r,t[e+1]=this.g,t[e+2]=this.b,t}fromBufferAttribute(t,e){return this.r=t.getX(e),this.g=t.getY(e),this.b=t.getZ(e),this}toJSON(){return this.getHex()}*[Symbol.iterator](){yield this.r,yield this.g,yield this.b}},vn=new $t;$t.NAMES=Hm;var _1=0,qi=class extends ar{constructor(){super(),this.isMaterial=!0,Object.defineProperty(this,"id",{value:_1++}),this.uuid=wa(),this.name="",this.type="Material",this.blending=os,this.side=Mi,this.vertexColors=!1,this.opacity=1,this.transparent=!1,this.alphaHash=!1,this.blendSrc=Hc,this.blendDst=Gc,this.blendEquation=Er,this.blendSrcAlpha=null,this.blendDstAlpha=null,this.blendEquationAlpha=null,this.blendColor=new $t(0,0,0),this.blendAlpha=0,this.depthFunc=as,this.depthTest=!0,this.depthWrite=!0,this.stencilWriteMask=255,this.stencilFunc=Bu,this.stencilRef=0,this.stencilFuncMask=255,this.stencilFail=ss,this.stencilZFail=ss,this.stencilZPass=ss,this.stencilWrite=!1,this.clippingPlanes=null,this.clipIntersection=!1,this.clipShadows=!1,this.shadowSide=null,this.colorWrite=!0,this.precision=null,this.polygonOffset=!1,this.polygonOffsetFactor=0,this.polygonOffsetUnits=0,this.dithering=!1,this.alphaToCoverage=!1,this.premultipliedAlpha=!1,this.forceSinglePass=!1,this.allowOverride=!0,this.visible=!0,this.toneMapped=!0,this.userData={},this.version=0,this._alphaTest=0}get alphaTest(){return this._alphaTest}set alphaTest(t){this._alphaTest>0!=t>0&&this.version++,this._alphaTest=t}onBeforeRender(){}onBeforeCompile(){}customProgramCacheKey(){return this.onBeforeCompile.toString()}setValues(t){if(t!==void 0)for(let e in t){let n=t[e];if(n===void 0){console.warn(`THREE.Material: parameter '${e}' has value of undefined.`);continue}let r=this[e];if(r===void 0){console.warn(`THREE.Material: '${e}' is not a property of THREE.${this.type}.`);continue}r&&r.isColor?r.set(n):r&&r.isVector3&&n&&n.isVector3?r.copy(n):this[e]=n}}toJSON(t){let e=t===void 0||typeof t=="string";e&&(t={textures:{},images:{}});let n={metadata:{version:4.7,type:"Material",generator:"Material.toJSON"}};n.uuid=this.uuid,n.type=this.type,this.name!==""&&(n.name=this.name),this.color&&this.color.isColor&&(n.color=this.color.getHex()),this.roughness!==void 0&&(n.roughness=this.roughness),this.metalness!==void 0&&(n.metalness=this.metalness),this.sheen!==void 0&&(n.sheen=this.sheen),this.sheenColor&&this.sheenColor.isColor&&(n.sheenColor=this.sheenColor.getHex()),this.sheenRoughness!==void 0&&(n.sheenRoughness=this.sheenRoughness),this.emissive&&this.emissive.isColor&&(n.emissive=this.emissive.getHex()),this.emissiveIntensity!==void 0&&this.emissiveIntensity!==1&&(n.emissiveIntensity=this.emissiveIntensity),this.specular&&this.specular.isColor&&(n.specular=this.specular.getHex()),this.specularIntensity!==void 0&&(n.specularIntensity=this.specularIntensity),this.specularColor&&this.specularColor.isColor&&(n.specularColor=this.specularColor.getHex()),this.shininess!==void 0&&(n.shininess=this.shininess),this.clearcoat!==void 0&&(n.clearcoat=this.clearcoat),this.clearcoatRoughness!==void 0&&(n.clearcoatRoughness=this.clearcoatRoughness),this.clearcoatMap&&this.clearcoatMap.isTexture&&(n.clearcoatMap=this.clearcoatMap.toJSON(t).uuid),this.clearcoatRoughnessMap&&this.clearcoatRoughnessMap.isTexture&&(n.clearcoatRoughnessMap=this.clearcoatRoughnessMap.toJSON(t).uuid),this.clearcoatNormalMap&&this.clearcoatNormalMap.isTexture&&(n.clearcoatNormalMap=this.clearcoatNormalMap.toJSON(t).uuid,n.clearcoatNormalScale=this.clearcoatNormalScale.toArray()),this.sheenColorMap&&this.sheenColorMap.isTexture&&(n.sheenColorMap=this.sheenColorMap.toJSON(t).uuid),this.sheenRoughnessMap&&this.sheenRoughnessMap.isTexture&&(n.sheenRoughnessMap=this.sheenRoughnessMap.toJSON(t).uuid),this.dispersion!==void 0&&(n.dispersion=this.dispersion),this.iridescence!==void 0&&(n.iridescence=this.iridescence),this.iridescenceIOR!==void 0&&(n.iridescenceIOR=this.iridescenceIOR),this.iridescenceThicknessRange!==void 0&&(n.iridescenceThicknessRange=this.iridescenceThicknessRange),this.iridescenceMap&&this.iridescenceMap.isTexture&&(n.iridescenceMap=this.iridescenceMap.toJSON(t).uuid),this.iridescenceThicknessMap&&this.iridescenceThicknessMap.isTexture&&(n.iridescenceThicknessMap=this.iridescenceThicknessMap.toJSON(t).uuid),this.anisotropy!==void 0&&(n.anisotropy=this.anisotropy),this.anisotropyRotation!==void 0&&(n.anisotropyRotation=this.anisotropyRotation),this.anisotropyMap&&this.anisotropyMap.isTexture&&(n.anisotropyMap=this.anisotropyMap.toJSON(t).uuid),this.map&&this.map.isTexture&&(n.map=this.map.toJSON(t).uuid),this.matcap&&this.matcap.isTexture&&(n.matcap=this.matcap.toJSON(t).uuid),this.alphaMap&&this.alphaMap.isTexture&&(n.alphaMap=this.alphaMap.toJSON(t).uuid),this.lightMap&&this.lightMap.isTexture&&(n.lightMap=this.lightMap.toJSON(t).uuid,n.lightMapIntensity=this.lightMapIntensity),this.aoMap&&this.aoMap.isTexture&&(n.aoMap=this.aoMap.toJSON(t).uuid,n.aoMapIntensity=this.aoMapIntensity),this.bumpMap&&this.bumpMap.isTexture&&(n.bumpMap=this.bumpMap.toJSON(t).uuid,n.bumpScale=this.bumpScale),this.normalMap&&this.normalMap.isTexture&&(n.normalMap=this.normalMap.toJSON(t).uuid,n.normalMapType=this.normalMapType,n.normalScale=this.normalScale.toArray()),this.displacementMap&&this.displacementMap.isTexture&&(n.displacementMap=this.displacementMap.toJSON(t).uuid,n.displacementScale=this.displacementScale,n.displacementBias=this.displacementBias),this.roughnessMap&&this.roughnessMap.isTexture&&(n.roughnessMap=this.roughnessMap.toJSON(t).uuid),this.metalnessMap&&this.metalnessMap.isTexture&&(n.metalnessMap=this.metalnessMap.toJSON(t).uuid),this.emissiveMap&&this.emissiveMap.isTexture&&(n.emissiveMap=this.emissiveMap.toJSON(t).uuid),this.specularMap&&this.specularMap.isTexture&&(n.specularMap=this.specularMap.toJSON(t).uuid),this.specularIntensityMap&&this.specularIntensityMap.isTexture&&(n.specularIntensityMap=this.specularIntensityMap.toJSON(t).uuid),this.specularColorMap&&this.specularColorMap.isTexture&&(n.specularColorMap=this.specularColorMap.toJSON(t).uuid),this.envMap&&this.envMap.isTexture&&(n.envMap=this.envMap.toJSON(t).uuid,this.combine!==void 0&&(n.combine=this.combine)),this.envMapRotation!==void 0&&(n.envMapRotation=this.envMapRotation.toArray()),this.envMapIntensity!==void 0&&(n.envMapIntensity=this.envMapIntensity),this.reflectivity!==void 0&&(n.reflectivity=this.reflectivity),this.refractionRatio!==void 0&&(n.refractionRatio=this.refractionRatio),this.gradientMap&&this.gradientMap.isTexture&&(n.gradientMap=this.gradientMap.toJSON(t).uuid),this.transmission!==void 0&&(n.transmission=this.transmission),this.transmissionMap&&this.transmissionMap.isTexture&&(n.transmissionMap=this.transmissionMap.toJSON(t).uuid),this.thickness!==void 0&&(n.thickness=this.thickness),this.thicknessMap&&this.thicknessMap.isTexture&&(n.thicknessMap=this.thicknessMap.toJSON(t).uuid),this.attenuationDistance!==void 0&&this.attenuationDistance!==1/0&&(n.attenuationDistance=this.attenuationDistance),this.attenuationColor!==void 0&&(n.attenuationColor=this.attenuationColor.getHex()),this.size!==void 0&&(n.size=this.size),this.shadowSide!==null&&(n.shadowSide=this.shadowSide),this.sizeAttenuation!==void 0&&(n.sizeAttenuation=this.sizeAttenuation),this.blending!==os&&(n.blending=this.blending),this.side!==Mi&&(n.side=this.side),this.vertexColors===!0&&(n.vertexColors=!0),this.opacity<1&&(n.opacity=this.opacity),this.transparent===!0&&(n.transparent=!0),this.blendSrc!==Hc&&(n.blendSrc=this.blendSrc),this.blendDst!==Gc&&(n.blendDst=this.blendDst),this.blendEquation!==Er&&(n.blendEquation=this.blendEquation),this.blendSrcAlpha!==null&&(n.blendSrcAlpha=this.blendSrcAlpha),this.blendDstAlpha!==null&&(n.blendDstAlpha=this.blendDstAlpha),this.blendEquationAlpha!==null&&(n.blendEquationAlpha=this.blendEquationAlpha),this.blendColor&&this.blendColor.isColor&&(n.blendColor=this.blendColor.getHex()),this.blendAlpha!==0&&(n.blendAlpha=this.blendAlpha),this.depthFunc!==as&&(n.depthFunc=this.depthFunc),this.depthTest===!1&&(n.depthTest=this.depthTest),this.depthWrite===!1&&(n.depthWrite=this.depthWrite),this.colorWrite===!1&&(n.colorWrite=this.colorWrite),this.stencilWriteMask!==255&&(n.stencilWriteMask=this.stencilWriteMask),this.stencilFunc!==Bu&&(n.stencilFunc=this.stencilFunc),this.stencilRef!==0&&(n.stencilRef=this.stencilRef),this.stencilFuncMask!==255&&(n.stencilFuncMask=this.stencilFuncMask),this.stencilFail!==ss&&(n.stencilFail=this.stencilFail),this.stencilZFail!==ss&&(n.stencilZFail=this.stencilZFail),this.stencilZPass!==ss&&(n.stencilZPass=this.stencilZPass),this.stencilWrite===!0&&(n.stencilWrite=this.stencilWrite),this.rotation!==void 0&&this.rotation!==0&&(n.rotation=this.rotation),this.polygonOffset===!0&&(n.polygonOffset=!0),this.polygonOffsetFactor!==0&&(n.polygonOffsetFactor=this.polygonOffsetFactor),this.polygonOffsetUnits!==0&&(n.polygonOffsetUnits=this.polygonOffsetUnits),this.linewidth!==void 0&&this.linewidth!==1&&(n.linewidth=this.linewidth),this.dashSize!==void 0&&(n.dashSize=this.dashSize),this.gapSize!==void 0&&(n.gapSize=this.gapSize),this.scale!==void 0&&(n.scale=this.scale),this.dithering===!0&&(n.dithering=!0),this.alphaTest>0&&(n.alphaTest=this.alphaTest),this.alphaHash===!0&&(n.alphaHash=!0),this.alphaToCoverage===!0&&(n.alphaToCoverage=!0),this.premultipliedAlpha===!0&&(n.premultipliedAlpha=!0),this.forceSinglePass===!0&&(n.forceSinglePass=!0),this.wireframe===!0&&(n.wireframe=!0),this.wireframeLinewidth>1&&(n.wireframeLinewidth=this.wireframeLinewidth),this.wireframeLinecap!=="round"&&(n.wireframeLinecap=this.wireframeLinecap),this.wireframeLinejoin!=="round"&&(n.wireframeLinejoin=this.wireframeLinejoin),this.flatShading===!0&&(n.flatShading=!0),this.visible===!1&&(n.visible=!1),this.toneMapped===!1&&(n.toneMapped=!1),this.fog===!1&&(n.fog=!1),Object.keys(this.userData).length>0&&(n.userData=this.userData);function r(s){let a=[];for(let l in s){let u=s[l];delete u.metadata,a.push(u)}return a}if(e){let s=r(t.textures),a=r(t.images);s.length>0&&(n.textures=s),a.length>0&&(n.images=a)}return n}clone(){return new this.constructor().copy(this)}copy(t){this.name=t.name,this.blending=t.blending,this.side=t.side,this.vertexColors=t.vertexColors,this.opacity=t.opacity,this.transparent=t.transparent,this.blendSrc=t.blendSrc,this.blendDst=t.blendDst,this.blendEquation=t.blendEquation,this.blendSrcAlpha=t.blendSrcAlpha,this.blendDstAlpha=t.blendDstAlpha,this.blendEquationAlpha=t.blendEquationAlpha,this.blendColor.copy(t.blendColor),this.blendAlpha=t.blendAlpha,this.depthFunc=t.depthFunc,this.depthTest=t.depthTest,this.depthWrite=t.depthWrite,this.stencilWriteMask=t.stencilWriteMask,this.stencilFunc=t.stencilFunc,this.stencilRef=t.stencilRef,this.stencilFuncMask=t.stencilFuncMask,this.stencilFail=t.stencilFail,this.stencilZFail=t.stencilZFail,this.stencilZPass=t.stencilZPass,this.stencilWrite=t.stencilWrite;let e=t.clippingPlanes,n=null;if(e!==null){let r=e.length;n=new Array(r);for(let s=0;s!==r;++s)n[s]=e[s].clone()}return this.clippingPlanes=n,this.clipIntersection=t.clipIntersection,this.clipShadows=t.clipShadows,this.shadowSide=t.shadowSide,this.colorWrite=t.colorWrite,this.precision=t.precision,this.polygonOffset=t.polygonOffset,this.polygonOffsetFactor=t.polygonOffsetFactor,this.polygonOffsetUnits=t.polygonOffsetUnits,this.dithering=t.dithering,this.alphaTest=t.alphaTest,this.alphaHash=t.alphaHash,this.alphaToCoverage=t.alphaToCoverage,this.premultipliedAlpha=t.premultipliedAlpha,this.forceSinglePass=t.forceSinglePass,this.visible=t.visible,this.toneMapped=t.toneMapped,this.userData=JSON.parse(JSON.stringify(t.userData)),this}dispose(){this.dispatchEvent({type:"dispose"})}set needsUpdate(t){t===!0&&this.version++}},wi=class extends qi{constructor(t){super(),this.isMeshBasicMaterial=!0,this.type="MeshBasicMaterial",this.color=new $t(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Cn,this.combine=yl,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.color.copy(t.color),this.map=t.map,this.lightMap=t.lightMap,this.lightMapIntensity=t.lightMapIntensity,this.aoMap=t.aoMap,this.aoMapIntensity=t.aoMapIntensity,this.specularMap=t.specularMap,this.alphaMap=t.alphaMap,this.envMap=t.envMap,this.envMapRotation.copy(t.envMapRotation),this.combine=t.combine,this.reflectivity=t.reflectivity,this.refractionRatio=t.refractionRatio,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.wireframeLinecap=t.wireframeLinecap,this.wireframeLinejoin=t.wireframeLinejoin,this.fog=t.fog,this}};var Ge=new K,Cc=new ge,v1=0,en=class{constructor(t,e,n=!1){if(Array.isArray(t))throw new TypeError("THREE.BufferAttribute: array should be a Typed Array.");this.isBufferAttribute=!0,Object.defineProperty(this,"id",{value:v1++}),this.name="",this.array=t,this.itemSize=e,this.count=t!==void 0?t.length/e:0,this.normalized=n,this.usage=zu,this.updateRanges=[],this.gpuType=Ci,this.version=0}onUploadCallback(){}set needsUpdate(t){t===!0&&this.version++}setUsage(t){return this.usage=t,this}addUpdateRange(t,e){this.updateRanges.push({start:t,count:e})}clearUpdateRanges(){this.updateRanges.length=0}copy(t){return this.name=t.name,this.array=new t.array.constructor(t.array),this.itemSize=t.itemSize,this.count=t.count,this.normalized=t.normalized,this.usage=t.usage,this.gpuType=t.gpuType,this}copyAt(t,e,n){t*=this.itemSize,n*=e.itemSize;for(let r=0,s=this.itemSize;r<s;r++)this.array[t+r]=e.array[n+r];return this}copyArray(t){return this.array.set(t),this}applyMatrix3(t){if(this.itemSize===2)for(let e=0,n=this.count;e<n;e++)Cc.fromBufferAttribute(this,e),Cc.applyMatrix3(t),this.setXY(e,Cc.x,Cc.y);else if(this.itemSize===3)for(let e=0,n=this.count;e<n;e++)Ge.fromBufferAttribute(this,e),Ge.applyMatrix3(t),this.setXYZ(e,Ge.x,Ge.y,Ge.z);return this}applyMatrix4(t){for(let e=0,n=this.count;e<n;e++)Ge.fromBufferAttribute(this,e),Ge.applyMatrix4(t),this.setXYZ(e,Ge.x,Ge.y,Ge.z);return this}applyNormalMatrix(t){for(let e=0,n=this.count;e<n;e++)Ge.fromBufferAttribute(this,e),Ge.applyNormalMatrix(t),this.setXYZ(e,Ge.x,Ge.y,Ge.z);return this}transformDirection(t){for(let e=0,n=this.count;e<n;e++)Ge.fromBufferAttribute(this,e),Ge.transformDirection(t),this.setXYZ(e,Ge.x,Ge.y,Ge.z);return this}set(t,e=0){return this.array.set(t,e),this}getComponent(t,e){let n=this.array[t*this.itemSize+e];return this.normalized&&(n=ko(n,this.array)),n}setComponent(t,e,n){return this.normalized&&(n=Ln(n,this.array)),this.array[t*this.itemSize+e]=n,this}getX(t){let e=this.array[t*this.itemSize];return this.normalized&&(e=ko(e,this.array)),e}setX(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize]=e,this}getY(t){let e=this.array[t*this.itemSize+1];return this.normalized&&(e=ko(e,this.array)),e}setY(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize+1]=e,this}getZ(t){let e=this.array[t*this.itemSize+2];return this.normalized&&(e=ko(e,this.array)),e}setZ(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize+2]=e,this}getW(t){let e=this.array[t*this.itemSize+3];return this.normalized&&(e=ko(e,this.array)),e}setW(t,e){return this.normalized&&(e=Ln(e,this.array)),this.array[t*this.itemSize+3]=e,this}setXY(t,e,n){return t*=this.itemSize,this.normalized&&(e=Ln(e,this.array),n=Ln(n,this.array)),this.array[t+0]=e,this.array[t+1]=n,this}setXYZ(t,e,n,r){return t*=this.itemSize,this.normalized&&(e=Ln(e,this.array),n=Ln(n,this.array),r=Ln(r,this.array)),this.array[t+0]=e,this.array[t+1]=n,this.array[t+2]=r,this}setXYZW(t,e,n,r,s){return t*=this.itemSize,this.normalized&&(e=Ln(e,this.array),n=Ln(n,this.array),r=Ln(r,this.array),s=Ln(s,this.array)),this.array[t+0]=e,this.array[t+1]=n,this.array[t+2]=r,this.array[t+3]=s,this}onUpload(t){return this.onUploadCallback=t,this}clone(){return new this.constructor(this.array,this.itemSize).copy(this)}toJSON(){let t={itemSize:this.itemSize,type:this.array.constructor.name,array:Array.from(this.array),normalized:this.normalized};return this.name!==""&&(t.name=this.name),this.usage!==zu&&(t.usage=this.usage),t}};var Qo=class extends en{constructor(t,e,n){super(new Uint16Array(t),e,n)}};var ta=class extends en{constructor(t,e,n){super(new Uint32Array(t),e,n)}};var ue=class extends en{constructor(t,e,n){super(new Float32Array(t),e,n)}},y1=0,ri=new Le,Iu=new un,Xs=new K,qn=new Xi,Ho=new Xi,tn=new K,Be=class i extends ar{constructor(){super(),this.isBufferGeometry=!0,Object.defineProperty(this,"id",{value:y1++}),this.uuid=wa(),this.name="",this.type="BufferGeometry",this.index=null,this.indirect=null,this.attributes={},this.morphAttributes={},this.morphTargetsRelative=!1,this.groups=[],this.boundingBox=null,this.boundingSphere=null,this.drawRange={start:0,count:1/0},this.userData={}}getIndex(){return this.index}setIndex(t){return Array.isArray(t)?this.index=new(pf(t)?ta:Qo)(t,1):this.index=t,this}setIndirect(t){return this.indirect=t,this}getIndirect(){return this.indirect}getAttribute(t){return this.attributes[t]}setAttribute(t,e){return this.attributes[t]=e,this}deleteAttribute(t){return delete this.attributes[t],this}hasAttribute(t){return this.attributes[t]!==void 0}addGroup(t,e,n=0){this.groups.push({start:t,count:e,materialIndex:n})}clearGroups(){this.groups=[]}setDrawRange(t,e){this.drawRange.start=t,this.drawRange.count=e}applyMatrix4(t){let e=this.attributes.position;e!==void 0&&(e.applyMatrix4(t),e.needsUpdate=!0);let n=this.attributes.normal;if(n!==void 0){let s=new me().getNormalMatrix(t);n.applyNormalMatrix(s),n.needsUpdate=!0}let r=this.attributes.tangent;return r!==void 0&&(r.transformDirection(t),r.needsUpdate=!0),this.boundingBox!==null&&this.computeBoundingBox(),this.boundingSphere!==null&&this.computeBoundingSphere(),this}applyQuaternion(t){return ri.makeRotationFromQuaternion(t),this.applyMatrix4(ri),this}rotateX(t){return ri.makeRotationX(t),this.applyMatrix4(ri),this}rotateY(t){return ri.makeRotationY(t),this.applyMatrix4(ri),this}rotateZ(t){return ri.makeRotationZ(t),this.applyMatrix4(ri),this}translate(t,e,n){return ri.makeTranslation(t,e,n),this.applyMatrix4(ri),this}scale(t,e,n){return ri.makeScale(t,e,n),this.applyMatrix4(ri),this}lookAt(t){return Iu.lookAt(t),Iu.updateMatrix(),this.applyMatrix4(Iu.matrix),this}center(){return this.computeBoundingBox(),this.boundingBox.getCenter(Xs).negate(),this.translate(Xs.x,Xs.y,Xs.z),this}setFromPoints(t){let e=this.getAttribute("position");if(e===void 0){let n=[];for(let r=0,s=t.length;r<s;r++){let a=t[r];n.push(a.x,a.y,a.z||0)}this.setAttribute("position",new ue(n,3))}else{let n=Math.min(t.length,e.count);for(let r=0;r<n;r++){let s=t[r];e.setXYZ(r,s.x,s.y,s.z||0)}t.length>e.count&&console.warn("THREE.BufferGeometry: Buffer size too small for points data. Use .dispose() and create a new geometry."),e.needsUpdate=!0}return this}computeBoundingBox(){this.boundingBox===null&&(this.boundingBox=new Xi);let t=this.attributes.position,e=this.morphAttributes.position;if(t&&t.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingBox(): GLBufferAttribute requires a manual bounding box.",this),this.boundingBox.set(new K(-1/0,-1/0,-1/0),new K(1/0,1/0,1/0));return}if(t!==void 0){if(this.boundingBox.setFromBufferAttribute(t),e)for(let n=0,r=e.length;n<r;n++){let s=e[n];qn.setFromBufferAttribute(s),this.morphTargetsRelative?(tn.addVectors(this.boundingBox.min,qn.min),this.boundingBox.expandByPoint(tn),tn.addVectors(this.boundingBox.max,qn.max),this.boundingBox.expandByPoint(tn)):(this.boundingBox.expandByPoint(qn.min),this.boundingBox.expandByPoint(qn.max))}}else this.boundingBox.makeEmpty();(isNaN(this.boundingBox.min.x)||isNaN(this.boundingBox.min.y)||isNaN(this.boundingBox.min.z))&&console.error('THREE.BufferGeometry.computeBoundingBox(): Computed min/max have NaN values. The "position" attribute is likely to have NaN values.',this)}computeBoundingSphere(){this.boundingSphere===null&&(this.boundingSphere=new cr);let t=this.attributes.position,e=this.morphAttributes.position;if(t&&t.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingSphere(): GLBufferAttribute requires a manual bounding sphere.",this),this.boundingSphere.set(new K,1/0);return}if(t){let n=this.boundingSphere.center;if(qn.setFromBufferAttribute(t),e)for(let s=0,a=e.length;s<a;s++){let l=e[s];Ho.setFromBufferAttribute(l),this.morphTargetsRelative?(tn.addVectors(qn.min,Ho.min),qn.expandByPoint(tn),tn.addVectors(qn.max,Ho.max),qn.expandByPoint(tn)):(qn.expandByPoint(Ho.min),qn.expandByPoint(Ho.max))}qn.getCenter(n);let r=0;for(let s=0,a=t.count;s<a;s++)tn.fromBufferAttribute(t,s),r=Math.max(r,n.distanceToSquared(tn));if(e)for(let s=0,a=e.length;s<a;s++){let l=e[s],u=this.morphTargetsRelative;for(let h=0,d=l.count;h<d;h++)tn.fromBufferAttribute(l,h),u&&(Xs.fromBufferAttribute(t,h),tn.add(Xs)),r=Math.max(r,n.distanceToSquared(tn))}this.boundingSphere.radius=Math.sqrt(r),isNaN(this.boundingSphere.radius)&&console.error('THREE.BufferGeometry.computeBoundingSphere(): Computed radius is NaN. The "position" attribute is likely to have NaN values.',this)}}computeTangents(){let t=this.index,e=this.attributes;if(t===null||e.position===void 0||e.normal===void 0||e.uv===void 0){console.error("THREE.BufferGeometry: .computeTangents() failed. Missing required attributes (index, position, normal or uv)");return}let n=e.position,r=e.normal,s=e.uv;this.hasAttribute("tangent")===!1&&this.setAttribute("tangent",new en(new Float32Array(4*n.count),4));let a=this.getAttribute("tangent"),l=[],u=[];for(let I=0;I<n.count;I++)l[I]=new K,u[I]=new K;let h=new K,d=new K,f=new K,m=new ge,g=new ge,x=new ge,b=new K,y=new K;function _(I,P,C){h.fromBufferAttribute(n,I),d.fromBufferAttribute(n,P),f.fromBufferAttribute(n,C),m.fromBufferAttribute(s,I),g.fromBufferAttribute(s,P),x.fromBufferAttribute(s,C),d.sub(h),f.sub(h),g.sub(m),x.sub(m);let z=1/(g.x*x.y-x.x*g.y);isFinite(z)&&(b.copy(d).multiplyScalar(x.y).addScaledVector(f,-g.y).multiplyScalar(z),y.copy(f).multiplyScalar(g.x).addScaledVector(d,-x.x).multiplyScalar(z),l[I].add(b),l[P].add(b),l[C].add(b),u[I].add(y),u[P].add(y),u[C].add(y))}let E=this.groups;E.length===0&&(E=[{start:0,count:t.count}]);for(let I=0,P=E.length;I<P;++I){let C=E[I],z=C.start,L=C.count;for(let X=z,B=z+L;X<B;X+=3)_(t.getX(X+0),t.getX(X+1),t.getX(X+2))}let w=new K,S=new K,A=new K,R=new K;function N(I){A.fromBufferAttribute(r,I),R.copy(A);let P=l[I];w.copy(P),w.sub(A.multiplyScalar(A.dot(P))).normalize(),S.crossVectors(R,P);let z=S.dot(u[I])<0?-1:1;a.setXYZW(I,w.x,w.y,w.z,z)}for(let I=0,P=E.length;I<P;++I){let C=E[I],z=C.start,L=C.count;for(let X=z,B=z+L;X<B;X+=3)N(t.getX(X+0)),N(t.getX(X+1)),N(t.getX(X+2))}}computeVertexNormals(){let t=this.index,e=this.getAttribute("position");if(e!==void 0){let n=this.getAttribute("normal");if(n===void 0)n=new en(new Float32Array(e.count*3),3),this.setAttribute("normal",n);else for(let m=0,g=n.count;m<g;m++)n.setXYZ(m,0,0,0);let r=new K,s=new K,a=new K,l=new K,u=new K,h=new K,d=new K,f=new K;if(t)for(let m=0,g=t.count;m<g;m+=3){let x=t.getX(m+0),b=t.getX(m+1),y=t.getX(m+2);r.fromBufferAttribute(e,x),s.fromBufferAttribute(e,b),a.fromBufferAttribute(e,y),d.subVectors(a,s),f.subVectors(r,s),d.cross(f),l.fromBufferAttribute(n,x),u.fromBufferAttribute(n,b),h.fromBufferAttribute(n,y),l.add(d),u.add(d),h.add(d),n.setXYZ(x,l.x,l.y,l.z),n.setXYZ(b,u.x,u.y,u.z),n.setXYZ(y,h.x,h.y,h.z)}else for(let m=0,g=e.count;m<g;m+=3)r.fromBufferAttribute(e,m+0),s.fromBufferAttribute(e,m+1),a.fromBufferAttribute(e,m+2),d.subVectors(a,s),f.subVectors(r,s),d.cross(f),n.setXYZ(m+0,d.x,d.y,d.z),n.setXYZ(m+1,d.x,d.y,d.z),n.setXYZ(m+2,d.x,d.y,d.z);this.normalizeNormals(),n.needsUpdate=!0}}normalizeNormals(){let t=this.attributes.normal;for(let e=0,n=t.count;e<n;e++)tn.fromBufferAttribute(t,e),tn.normalize(),t.setXYZ(e,tn.x,tn.y,tn.z)}toNonIndexed(){function t(l,u){let h=l.array,d=l.itemSize,f=l.normalized,m=new h.constructor(u.length*d),g=0,x=0;for(let b=0,y=u.length;b<y;b++){l.isInterleavedBufferAttribute?g=u[b]*l.data.stride+l.offset:g=u[b]*d;for(let _=0;_<d;_++)m[x++]=h[g++]}return new en(m,d,f)}if(this.index===null)return console.warn("THREE.BufferGeometry.toNonIndexed(): BufferGeometry is already non-indexed."),this;let e=new i,n=this.index.array,r=this.attributes;for(let l in r){let u=r[l],h=t(u,n);e.setAttribute(l,h)}let s=this.morphAttributes;for(let l in s){let u=[],h=s[l];for(let d=0,f=h.length;d<f;d++){let m=h[d],g=t(m,n);u.push(g)}e.morphAttributes[l]=u}e.morphTargetsRelative=this.morphTargetsRelative;let a=this.groups;for(let l=0,u=a.length;l<u;l++){let h=a[l];e.addGroup(h.start,h.count,h.materialIndex)}return e}toJSON(){let t={metadata:{version:4.7,type:"BufferGeometry",generator:"BufferGeometry.toJSON"}};if(t.uuid=this.uuid,t.type=this.type,this.name!==""&&(t.name=this.name),Object.keys(this.userData).length>0&&(t.userData=this.userData),this.parameters!==void 0){let u=this.parameters;for(let h in u)u[h]!==void 0&&(t[h]=u[h]);return t}t.data={attributes:{}};let e=this.index;e!==null&&(t.data.index={type:e.array.constructor.name,array:Array.prototype.slice.call(e.array)});let n=this.attributes;for(let u in n){let h=n[u];t.data.attributes[u]=h.toJSON(t.data)}let r={},s=!1;for(let u in this.morphAttributes){let h=this.morphAttributes[u],d=[];for(let f=0,m=h.length;f<m;f++){let g=h[f];d.push(g.toJSON(t.data))}d.length>0&&(r[u]=d,s=!0)}s&&(t.data.morphAttributes=r,t.data.morphTargetsRelative=this.morphTargetsRelative);let a=this.groups;a.length>0&&(t.data.groups=JSON.parse(JSON.stringify(a)));let l=this.boundingSphere;return l!==null&&(t.data.boundingSphere=l.toJSON()),t}clone(){return new this.constructor().copy(this)}copy(t){this.index=null,this.attributes={},this.morphAttributes={},this.groups=[],this.boundingBox=null,this.boundingSphere=null;let e={};this.name=t.name;let n=t.index;n!==null&&this.setIndex(n.clone());let r=t.attributes;for(let h in r){let d=r[h];this.setAttribute(h,d.clone(e))}let s=t.morphAttributes;for(let h in s){let d=[],f=s[h];for(let m=0,g=f.length;m<g;m++)d.push(f[m].clone(e));this.morphAttributes[h]=d}this.morphTargetsRelative=t.morphTargetsRelative;let a=t.groups;for(let h=0,d=a.length;h<d;h++){let f=a[h];this.addGroup(f.start,f.count,f.materialIndex)}let l=t.boundingBox;l!==null&&(this.boundingBox=l.clone());let u=t.boundingSphere;return u!==null&&(this.boundingSphere=u.clone()),this.drawRange.start=t.drawRange.start,this.drawRange.count=t.drawRange.count,this.userData=t.userData,this}dispose(){this.dispatchEvent({type:"dispose"})}},Vp=new Le,is=new Jo,Rc=new cr,Hp=new K,Pc=new K,Ic=new K,Dc=new K,Du=new K,Fc=new K,Gp=new K,Lc=new K,Ie=class extends un{constructor(t=new Be,e=new wi){super(),this.isMesh=!0,this.type="Mesh",this.geometry=t,this.material=e,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.count=1,this.updateMorphTargets()}copy(t,e){return super.copy(t,e),t.morphTargetInfluences!==void 0&&(this.morphTargetInfluences=t.morphTargetInfluences.slice()),t.morphTargetDictionary!==void 0&&(this.morphTargetDictionary=Object.assign({},t.morphTargetDictionary)),this.material=Array.isArray(t.material)?t.material.slice():t.material,this.geometry=t.geometry,this}updateMorphTargets(){let e=this.geometry.morphAttributes,n=Object.keys(e);if(n.length>0){let r=e[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let s=0,a=r.length;s<a;s++){let l=r[s].name||String(s);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=s}}}}getVertexPosition(t,e){let n=this.geometry,r=n.attributes.position,s=n.morphAttributes.position,a=n.morphTargetsRelative;e.fromBufferAttribute(r,t);let l=this.morphTargetInfluences;if(s&&l){Fc.set(0,0,0);for(let u=0,h=s.length;u<h;u++){let d=l[u],f=s[u];d!==0&&(Du.fromBufferAttribute(f,t),a?Fc.addScaledVector(Du,d):Fc.addScaledVector(Du.sub(e),d))}e.add(Fc)}return e}raycast(t,e){let n=this.geometry,r=this.material,s=this.matrixWorld;r!==void 0&&(n.boundingSphere===null&&n.computeBoundingSphere(),Rc.copy(n.boundingSphere),Rc.applyMatrix4(s),is.copy(t.ray).recast(t.near),!(Rc.containsPoint(is.origin)===!1&&(is.intersectSphere(Rc,Hp)===null||is.origin.distanceToSquared(Hp)>(t.far-t.near)**2))&&(Vp.copy(s).invert(),is.copy(t.ray).applyMatrix4(Vp),!(n.boundingBox!==null&&is.intersectsBox(n.boundingBox)===!1)&&this._computeIntersections(t,e,is)))}_computeIntersections(t,e,n){let r,s=this.geometry,a=this.material,l=s.index,u=s.attributes.position,h=s.attributes.uv,d=s.attributes.uv1,f=s.attributes.normal,m=s.groups,g=s.drawRange;if(l!==null)if(Array.isArray(a))for(let x=0,b=m.length;x<b;x++){let y=m[x],_=a[y.materialIndex],E=Math.max(y.start,g.start),w=Math.min(l.count,Math.min(y.start+y.count,g.start+g.count));for(let S=E,A=w;S<A;S+=3){let R=l.getX(S),N=l.getX(S+1),I=l.getX(S+2);r=Uc(this,_,t,n,h,d,f,R,N,I),r&&(r.faceIndex=Math.floor(S/3),r.face.materialIndex=y.materialIndex,e.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(l.count,g.start+g.count);for(let y=x,_=b;y<_;y+=3){let E=l.getX(y),w=l.getX(y+1),S=l.getX(y+2);r=Uc(this,a,t,n,h,d,f,E,w,S),r&&(r.faceIndex=Math.floor(y/3),e.push(r))}}else if(u!==void 0)if(Array.isArray(a))for(let x=0,b=m.length;x<b;x++){let y=m[x],_=a[y.materialIndex],E=Math.max(y.start,g.start),w=Math.min(u.count,Math.min(y.start+y.count,g.start+g.count));for(let S=E,A=w;S<A;S+=3){let R=S,N=S+1,I=S+2;r=Uc(this,_,t,n,h,d,f,R,N,I),r&&(r.faceIndex=Math.floor(S/3),r.face.materialIndex=y.materialIndex,e.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(u.count,g.start+g.count);for(let y=x,_=b;y<_;y+=3){let E=y,w=y+1,S=y+2;r=Uc(this,a,t,n,h,d,f,E,w,S),r&&(r.faceIndex=Math.floor(y/3),e.push(r))}}}};function x1(i,t,e,n,r,s,a,l){let u;if(t.side===fn?u=n.intersectTriangle(a,s,r,!0,l):u=n.intersectTriangle(r,s,a,t.side===Mi,l),u===null)return null;Lc.copy(l),Lc.applyMatrix4(i.matrixWorld);let h=e.ray.origin.distanceTo(Lc);return h<e.near||h>e.far?null:{distance:h,point:Lc.clone(),object:i}}function Uc(i,t,e,n,r,s,a,l,u,h){i.getVertexPosition(l,Pc),i.getVertexPosition(u,Ic),i.getVertexPosition(h,Dc);let d=x1(i,t,e,n,Pc,Ic,Dc,Gp);if(d){let f=new K;Mr.getBarycoord(Gp,Pc,Ic,Dc,f),r&&(d.uv=Mr.getInterpolatedAttribute(r,l,u,h,f,new ge)),s&&(d.uv1=Mr.getInterpolatedAttribute(s,l,u,h,f,new ge)),a&&(d.normal=Mr.getInterpolatedAttribute(a,l,u,h,f,new K),d.normal.dot(n.direction)>0&&d.normal.multiplyScalar(-1));let m={a:l,b:u,c:h,normal:new K,materialIndex:0};Mr.getNormal(Pc,Ic,Dc,m.normal),d.face=m,d.barycoord=f}return d}var Ar=class i extends Be{constructor(t=1,e=1,n=1,r=1,s=1,a=1){super(),this.type="BoxGeometry",this.parameters={width:t,height:e,depth:n,widthSegments:r,heightSegments:s,depthSegments:a};let l=this;r=Math.floor(r),s=Math.floor(s),a=Math.floor(a);let u=[],h=[],d=[],f=[],m=0,g=0;x("z","y","x",-1,-1,n,e,t,a,s,0),x("z","y","x",1,-1,n,e,-t,a,s,1),x("x","z","y",1,1,t,n,e,r,a,2),x("x","z","y",1,-1,t,n,-e,r,a,3),x("x","y","z",1,-1,t,e,n,r,s,4),x("x","y","z",-1,-1,t,e,-n,r,s,5),this.setIndex(u),this.setAttribute("position",new ue(h,3)),this.setAttribute("normal",new ue(d,3)),this.setAttribute("uv",new ue(f,2));function x(b,y,_,E,w,S,A,R,N,I,P){let C=S/N,z=A/I,L=S/2,X=A/2,B=R/2,q=N+1,W=I+1,$=0,G=0,j=new K;for(let nt=0;nt<W;nt++){let _t=nt*z-X;for(let Ft=0;Ft<q;Ft++){let Ht=Ft*C-L;j[b]=Ht*E,j[y]=_t*w,j[_]=B,h.push(j.x,j.y,j.z),j[b]=0,j[y]=0,j[_]=R>0?1:-1,d.push(j.x,j.y,j.z),f.push(Ft/N),f.push(1-nt/I),$+=1}}for(let nt=0;nt<I;nt++)for(let _t=0;_t<N;_t++){let Ft=m+_t+q*nt,Ht=m+_t+q*(nt+1),Kt=m+(_t+1)+q*(nt+1),ee=m+(_t+1)+q*nt;u.push(Ft,Ht,ee),u.push(Ht,Kt,ee),G+=6}l.addGroup(g,G,P),g+=G,m+=$}}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.width,t.height,t.depth,t.widthSegments,t.heightSegments,t.depthSegments)}};function ds(i){let t={};for(let e in i){t[e]={};for(let n in i[e]){let r=i[e][n];r&&(r.isColor||r.isMatrix3||r.isMatrix4||r.isVector2||r.isVector3||r.isVector4||r.isTexture||r.isQuaternion)?r.isRenderTargetTexture?(console.warn("UniformsUtils: Textures of render targets cannot be cloned via cloneUniforms() or mergeUniforms()."),t[e][n]=null):t[e][n]=r.clone():Array.isArray(r)?t[e][n]=r.slice():t[e][n]=r}}return t}function bn(i){let t={};for(let e=0;e<i.length;e++){let n=ds(i[e]);for(let r in n)t[r]=n[r]}return t}function b1(i){let t=[];for(let e=0;e<i.length;e++)t.push(i[e].clone());return t}function mf(i){let t=i.getRenderTarget();return t===null?i.outputColorSpace:t.isXRRenderTarget===!0?t.texture.colorSpace:Te.workingColorSpace}var Gm={clone:ds,merge:bn},S1=`void main() {
	gl_Position = projectionMatrix * modelViewMatrix * vec4( position, 1.0 );
}`,M1=`void main() {
	gl_FragColor = vec4( 1.0, 0.0, 0.0, 1.0 );
}`,Ei=class extends qi{constructor(t){super(),this.isShaderMaterial=!0,this.type="ShaderMaterial",this.defines={},this.uniforms={},this.uniformsGroups=[],this.vertexShader=S1,this.fragmentShader=M1,this.linewidth=1,this.wireframe=!1,this.wireframeLinewidth=1,this.fog=!1,this.lights=!1,this.clipping=!1,this.forceSinglePass=!0,this.extensions={clipCullDistance:!1,multiDraw:!1},this.defaultAttributeValues={color:[1,1,1],uv:[0,0],uv1:[0,0]},this.index0AttributeName=void 0,this.uniformsNeedUpdate=!1,this.glslVersion=null,t!==void 0&&this.setValues(t)}copy(t){return super.copy(t),this.fragmentShader=t.fragmentShader,this.vertexShader=t.vertexShader,this.uniforms=ds(t.uniforms),this.uniformsGroups=b1(t.uniformsGroups),this.defines=Object.assign({},t.defines),this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.fog=t.fog,this.lights=t.lights,this.clipping=t.clipping,this.extensions=Object.assign({},t.extensions),this.glslVersion=t.glslVersion,this}toJSON(t){let e=super.toJSON(t);e.glslVersion=this.glslVersion,e.uniforms={};for(let r in this.uniforms){let a=this.uniforms[r].value;a&&a.isTexture?e.uniforms[r]={type:"t",value:a.toJSON(t).uuid}:a&&a.isColor?e.uniforms[r]={type:"c",value:a.getHex()}:a&&a.isVector2?e.uniforms[r]={type:"v2",value:a.toArray()}:a&&a.isVector3?e.uniforms[r]={type:"v3",value:a.toArray()}:a&&a.isVector4?e.uniforms[r]={type:"v4",value:a.toArray()}:a&&a.isMatrix3?e.uniforms[r]={type:"m3",value:a.toArray()}:a&&a.isMatrix4?e.uniforms[r]={type:"m4",value:a.toArray()}:e.uniforms[r]={value:a}}Object.keys(this.defines).length>0&&(e.defines=this.defines),e.vertexShader=this.vertexShader,e.fragmentShader=this.fragmentShader,e.lights=this.lights,e.clipping=this.clipping;let n={};for(let r in this.extensions)this.extensions[r]===!0&&(n[r]=!0);return Object.keys(n).length>0&&(e.extensions=n),e}},ea=class extends un{constructor(){super(),this.isCamera=!0,this.type="Camera",this.matrixWorldInverse=new Le,this.projectionMatrix=new Le,this.projectionMatrixInverse=new Le,this.coordinateSystem=bi,this._reversedDepth=!1}get reversedDepth(){return this._reversedDepth}copy(t,e){return super.copy(t,e),this.matrixWorldInverse.copy(t.matrixWorldInverse),this.projectionMatrix.copy(t.projectionMatrix),this.projectionMatrixInverse.copy(t.projectionMatrixInverse),this.coordinateSystem=t.coordinateSystem,this}getWorldDirection(t){return super.getWorldDirection(t).negate()}updateMatrixWorld(t){super.updateMatrixWorld(t),this.matrixWorldInverse.copy(this.matrixWorld).invert()}updateWorldMatrix(t,e){super.updateWorldMatrix(t,e),this.matrixWorldInverse.copy(this.matrixWorld).invert()}clone(){return new this.constructor().copy(this)}},Sr=new K,Wp=new ge,Xp=new ge,En=class extends ea{constructor(t=50,e=1,n=.1,r=2e3){super(),this.isPerspectiveCamera=!0,this.type="PerspectiveCamera",this.fov=t,this.zoom=1,this.near=n,this.far=r,this.focus=10,this.aspect=e,this.view=null,this.filmGauge=35,this.filmOffset=0,this.updateProjectionMatrix()}copy(t,e){return super.copy(t,e),this.fov=t.fov,this.zoom=t.zoom,this.near=t.near,this.far=t.far,this.focus=t.focus,this.aspect=t.aspect,this.view=t.view===null?null:Object.assign({},t.view),this.filmGauge=t.filmGauge,this.filmOffset=t.filmOffset,this}setFocalLength(t){let e=.5*this.getFilmHeight()/t;this.fov=qc*2*Math.atan(e),this.updateProjectionMatrix()}getFocalLength(){let t=Math.tan(uu*.5*this.fov);return .5*this.getFilmHeight()/t}getEffectiveFOV(){return qc*2*Math.atan(Math.tan(uu*.5*this.fov)/this.zoom)}getFilmWidth(){return this.filmGauge*Math.min(this.aspect,1)}getFilmHeight(){return this.filmGauge/Math.max(this.aspect,1)}getViewBounds(t,e,n){Sr.set(-1,-1,.5).applyMatrix4(this.projectionMatrixInverse),e.set(Sr.x,Sr.y).multiplyScalar(-t/Sr.z),Sr.set(1,1,.5).applyMatrix4(this.projectionMatrixInverse),n.set(Sr.x,Sr.y).multiplyScalar(-t/Sr.z)}getViewSize(t,e){return this.getViewBounds(t,Wp,Xp),e.subVectors(Xp,Wp)}setViewOffset(t,e,n,r,s,a){this.aspect=t/e,this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=t,this.view.fullHeight=e,this.view.offsetX=n,this.view.offsetY=r,this.view.width=s,this.view.height=a,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let t=this.near,e=t*Math.tan(uu*.5*this.fov)/this.zoom,n=2*e,r=this.aspect*n,s=-.5*r,a=this.view;if(this.view!==null&&this.view.enabled){let u=a.fullWidth,h=a.fullHeight;s+=a.offsetX*r/u,e-=a.offsetY*n/h,r*=a.width/u,n*=a.height/h}let l=this.filmOffset;l!==0&&(s+=t*l/this.getFilmWidth()),this.projectionMatrix.makePerspective(s,s+r,e,e-n,t,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(t){let e=super.toJSON(t);return e.object.fov=this.fov,e.object.zoom=this.zoom,e.object.near=this.near,e.object.far=this.far,e.object.focus=this.focus,e.object.aspect=this.aspect,this.view!==null&&(e.object.view=Object.assign({},this.view)),e.object.filmGauge=this.filmGauge,e.object.filmOffset=this.filmOffset,e}},qs=-90,$s=1,Zc=class extends un{constructor(t,e,n){super(),this.type="CubeCamera",this.renderTarget=n,this.coordinateSystem=null,this.activeMipmapLevel=0;let r=new En(qs,$s,t,e);r.layers=this.layers,this.add(r);let s=new En(qs,$s,t,e);s.layers=this.layers,this.add(s);let a=new En(qs,$s,t,e);a.layers=this.layers,this.add(a);let l=new En(qs,$s,t,e);l.layers=this.layers,this.add(l);let u=new En(qs,$s,t,e);u.layers=this.layers,this.add(u);let h=new En(qs,$s,t,e);h.layers=this.layers,this.add(h)}updateCoordinateSystem(){let t=this.coordinateSystem,e=this.children.concat(),[n,r,s,a,l,u]=e;for(let h of e)this.remove(h);if(t===bi)n.up.set(0,1,0),n.lookAt(1,0,0),r.up.set(0,1,0),r.lookAt(-1,0,0),s.up.set(0,0,-1),s.lookAt(0,1,0),a.up.set(0,0,1),a.lookAt(0,-1,0),l.up.set(0,1,0),l.lookAt(0,0,1),u.up.set(0,1,0),u.lookAt(0,0,-1);else if(t===Yo)n.up.set(0,-1,0),n.lookAt(-1,0,0),r.up.set(0,-1,0),r.lookAt(1,0,0),s.up.set(0,0,1),s.lookAt(0,1,0),a.up.set(0,0,-1),a.lookAt(0,-1,0),l.up.set(0,-1,0),l.lookAt(0,0,1),u.up.set(0,-1,0),u.lookAt(0,0,-1);else throw new Error("THREE.CubeCamera.updateCoordinateSystem(): Invalid coordinate system: "+t);for(let h of e)this.add(h),h.updateMatrixWorld()}update(t,e){this.parent===null&&this.updateMatrixWorld();let{renderTarget:n,activeMipmapLevel:r}=this;this.coordinateSystem!==t.coordinateSystem&&(this.coordinateSystem=t.coordinateSystem,this.updateCoordinateSystem());let[s,a,l,u,h,d]=this.children,f=t.getRenderTarget(),m=t.getActiveCubeFace(),g=t.getActiveMipmapLevel(),x=t.xr.enabled;t.xr.enabled=!1;let b=n.texture.generateMipmaps;n.texture.generateMipmaps=!1,t.setRenderTarget(n,0,r),t.render(e,s),t.setRenderTarget(n,1,r),t.render(e,a),t.setRenderTarget(n,2,r),t.render(e,l),t.setRenderTarget(n,3,r),t.render(e,u),t.setRenderTarget(n,4,r),t.render(e,h),n.texture.generateMipmaps=b,t.setRenderTarget(n,5,r),t.render(e,d),t.setRenderTarget(f,m,g),t.xr.enabled=x,n.texture.needsPMREMUpdate=!0}},na=class extends An{constructor(t=[],e=us,n,r,s,a,l,u,h,d){super(t,e,n,r,s,a,l,u,h,d),this.isCubeTexture=!0,this.flipY=!1}get images(){return this.image}set images(t){this.image=t}},Jc=class extends Wi{constructor(t=1,e={}){super(t,t,e),this.isWebGLCubeRenderTarget=!0;let n={width:t,height:t,depth:1},r=[n,n,n,n,n,n];this.texture=new na(r),this._setTextureOptions(e),this.texture.isRenderTargetTexture=!0}fromEquirectangularTexture(t,e){this.texture.type=e.type,this.texture.colorSpace=e.colorSpace,this.texture.generateMipmaps=e.generateMipmaps,this.texture.minFilter=e.minFilter,this.texture.magFilter=e.magFilter;let n={uniforms:{tEquirect:{value:null}},vertexShader:`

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
			`},r=new Ar(5,5,5),s=new Ei({name:"CubemapFromEquirect",uniforms:ds(n.uniforms),vertexShader:n.vertexShader,fragmentShader:n.fragmentShader,side:fn,blending:lr});s.uniforms.tEquirect.value=e;let a=new Ie(r,s),l=e.minFilter;return e.minFilter===oi&&(e.minFilter=Tn),new Zc(1,10,this).update(t,a),e.minFilter=l,a.geometry.dispose(),a.material.dispose(),this}clear(t,e=!0,n=!0,r=!0){let s=t.getRenderTarget();for(let a=0;a<6;a++)t.setRenderTarget(this,a),t.clear(e,n,r);t.setRenderTarget(s)}},Si=class extends un{constructor(){super(),this.isGroup=!0,this.type="Group"}},w1={type:"move"},Qs=class{constructor(){this._targetRay=null,this._grip=null,this._hand=null}getHandSpace(){return this._hand===null&&(this._hand=new Si,this._hand.matrixAutoUpdate=!1,this._hand.visible=!1,this._hand.joints={},this._hand.inputState={pinching:!1}),this._hand}getTargetRaySpace(){return this._targetRay===null&&(this._targetRay=new Si,this._targetRay.matrixAutoUpdate=!1,this._targetRay.visible=!1,this._targetRay.hasLinearVelocity=!1,this._targetRay.linearVelocity=new K,this._targetRay.hasAngularVelocity=!1,this._targetRay.angularVelocity=new K),this._targetRay}getGripSpace(){return this._grip===null&&(this._grip=new Si,this._grip.matrixAutoUpdate=!1,this._grip.visible=!1,this._grip.hasLinearVelocity=!1,this._grip.linearVelocity=new K,this._grip.hasAngularVelocity=!1,this._grip.angularVelocity=new K),this._grip}dispatchEvent(t){return this._targetRay!==null&&this._targetRay.dispatchEvent(t),this._grip!==null&&this._grip.dispatchEvent(t),this._hand!==null&&this._hand.dispatchEvent(t),this}connect(t){if(t&&t.hand){let e=this._hand;if(e)for(let n of t.hand.values())this._getHandJoint(e,n)}return this.dispatchEvent({type:"connected",data:t}),this}disconnect(t){return this.dispatchEvent({type:"disconnected",data:t}),this._targetRay!==null&&(this._targetRay.visible=!1),this._grip!==null&&(this._grip.visible=!1),this._hand!==null&&(this._hand.visible=!1),this}update(t,e,n){let r=null,s=null,a=null,l=this._targetRay,u=this._grip,h=this._hand;if(t&&e.session.visibilityState!=="visible-blurred"){if(h&&t.hand){a=!0;for(let b of t.hand.values()){let y=e.getJointPose(b,n),_=this._getHandJoint(h,b);y!==null&&(_.matrix.fromArray(y.transform.matrix),_.matrix.decompose(_.position,_.rotation,_.scale),_.matrixWorldNeedsUpdate=!0,_.jointRadius=y.radius),_.visible=y!==null}let d=h.joints["index-finger-tip"],f=h.joints["thumb-tip"],m=d.position.distanceTo(f.position),g=.02,x=.005;h.inputState.pinching&&m>g+x?(h.inputState.pinching=!1,this.dispatchEvent({type:"pinchend",handedness:t.handedness,target:this})):!h.inputState.pinching&&m<=g-x&&(h.inputState.pinching=!0,this.dispatchEvent({type:"pinchstart",handedness:t.handedness,target:this}))}else u!==null&&t.gripSpace&&(s=e.getPose(t.gripSpace,n),s!==null&&(u.matrix.fromArray(s.transform.matrix),u.matrix.decompose(u.position,u.rotation,u.scale),u.matrixWorldNeedsUpdate=!0,s.linearVelocity?(u.hasLinearVelocity=!0,u.linearVelocity.copy(s.linearVelocity)):u.hasLinearVelocity=!1,s.angularVelocity?(u.hasAngularVelocity=!0,u.angularVelocity.copy(s.angularVelocity)):u.hasAngularVelocity=!1));l!==null&&(r=e.getPose(t.targetRaySpace,n),r===null&&s!==null&&(r=s),r!==null&&(l.matrix.fromArray(r.transform.matrix),l.matrix.decompose(l.position,l.rotation,l.scale),l.matrixWorldNeedsUpdate=!0,r.linearVelocity?(l.hasLinearVelocity=!0,l.linearVelocity.copy(r.linearVelocity)):l.hasLinearVelocity=!1,r.angularVelocity?(l.hasAngularVelocity=!0,l.angularVelocity.copy(r.angularVelocity)):l.hasAngularVelocity=!1,this.dispatchEvent(w1)))}return l!==null&&(l.visible=r!==null),u!==null&&(u.visible=s!==null),h!==null&&(h.visible=a!==null),this}_getHandJoint(t,e){if(t.joints[e.jointName]===void 0){let n=new Si;n.matrixAutoUpdate=!1,n.visible=!1,t.joints[e.jointName]=n,t.add(n)}return t.joints[e.jointName]}},ia=class i{constructor(t,e=25e-5){this.isFogExp2=!0,this.name="",this.color=new $t(t),this.density=e}clone(){return new i(this.color,this.density)}toJSON(){return{type:"FogExp2",name:this.name,color:this.color.getHex(),density:this.density}}};var Vu=class extends un{constructor(){super(),this.isScene=!0,this.type="Scene",this.background=null,this.environment=null,this.fog=null,this.backgroundBlurriness=0,this.backgroundIntensity=1,this.backgroundRotation=new Cn,this.environmentIntensity=1,this.environmentRotation=new Cn,this.overrideMaterial=null,typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}copy(t,e){return super.copy(t,e),t.background!==null&&(this.background=t.background.clone()),t.environment!==null&&(this.environment=t.environment.clone()),t.fog!==null&&(this.fog=t.fog.clone()),this.backgroundBlurriness=t.backgroundBlurriness,this.backgroundIntensity=t.backgroundIntensity,this.backgroundRotation.copy(t.backgroundRotation),this.environmentIntensity=t.environmentIntensity,this.environmentRotation.copy(t.environmentRotation),t.overrideMaterial!==null&&(this.overrideMaterial=t.overrideMaterial.clone()),this.matrixAutoUpdate=t.matrixAutoUpdate,this}toJSON(t){let e=super.toJSON(t);return this.fog!==null&&(e.object.fog=this.fog.toJSON()),this.backgroundBlurriness>0&&(e.object.backgroundBlurriness=this.backgroundBlurriness),this.backgroundIntensity!==1&&(e.object.backgroundIntensity=this.backgroundIntensity),e.object.backgroundRotation=this.backgroundRotation.toArray(),this.environmentIntensity!==1&&(e.object.environmentIntensity=this.environmentIntensity),e.object.environmentRotation=this.environmentRotation.toArray(),e}};var Cr=class extends An{constructor(t=null,e=1,n=1,r,s,a,l,u,h=Un,d=Un,f,m){super(null,a,l,u,h,d,r,s,f,m),this.isDataTexture=!0,this.image={data:t,width:e,height:n},this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var ra=class extends en{constructor(t,e,n,r=1){super(t,e,n),this.isInstancedBufferAttribute=!0,this.meshPerAttribute=r}copy(t){return super.copy(t),this.meshPerAttribute=t.meshPerAttribute,this}toJSON(){let t=super.toJSON();return t.meshPerAttribute=this.meshPerAttribute,t.isInstancedBufferAttribute=!0,t}},Ys=new Le,qp=new Le,Nc=[],$p=new Xi,E1=new Le,Go=new Ie,Wo=new cr,sa=class extends Ie{constructor(t,e,n){super(t,e),this.isInstancedMesh=!0,this.instanceMatrix=new ra(new Float32Array(n*16),16),this.instanceColor=null,this.morphTexture=null,this.count=n,this.boundingBox=null,this.boundingSphere=null;for(let r=0;r<n;r++)this.setMatrixAt(r,E1)}computeBoundingBox(){let t=this.geometry,e=this.count;this.boundingBox===null&&(this.boundingBox=new Xi),t.boundingBox===null&&t.computeBoundingBox(),this.boundingBox.makeEmpty();for(let n=0;n<e;n++)this.getMatrixAt(n,Ys),$p.copy(t.boundingBox).applyMatrix4(Ys),this.boundingBox.union($p)}computeBoundingSphere(){let t=this.geometry,e=this.count;this.boundingSphere===null&&(this.boundingSphere=new cr),t.boundingSphere===null&&t.computeBoundingSphere(),this.boundingSphere.makeEmpty();for(let n=0;n<e;n++)this.getMatrixAt(n,Ys),Wo.copy(t.boundingSphere).applyMatrix4(Ys),this.boundingSphere.union(Wo)}copy(t,e){return super.copy(t,e),this.instanceMatrix.copy(t.instanceMatrix),t.morphTexture!==null&&(this.morphTexture=t.morphTexture.clone()),t.instanceColor!==null&&(this.instanceColor=t.instanceColor.clone()),this.count=t.count,t.boundingBox!==null&&(this.boundingBox=t.boundingBox.clone()),t.boundingSphere!==null&&(this.boundingSphere=t.boundingSphere.clone()),this}getColorAt(t,e){e.fromArray(this.instanceColor.array,t*3)}getMatrixAt(t,e){e.fromArray(this.instanceMatrix.array,t*16)}getMorphAt(t,e){let n=e.morphTargetInfluences,r=this.morphTexture.source.data.data,s=n.length+1,a=t*s+1;for(let l=0;l<n.length;l++)n[l]=r[a+l]}raycast(t,e){let n=this.matrixWorld,r=this.count;if(Go.geometry=this.geometry,Go.material=this.material,Go.material!==void 0&&(this.boundingSphere===null&&this.computeBoundingSphere(),Wo.copy(this.boundingSphere),Wo.applyMatrix4(n),t.ray.intersectsSphere(Wo)!==!1))for(let s=0;s<r;s++){this.getMatrixAt(s,Ys),qp.multiplyMatrices(n,Ys),Go.matrixWorld=qp,Go.raycast(t,Nc);for(let a=0,l=Nc.length;a<l;a++){let u=Nc[a];u.instanceId=s,u.object=this,e.push(u)}Nc.length=0}}setColorAt(t,e){this.instanceColor===null&&(this.instanceColor=new ra(new Float32Array(this.instanceMatrix.count*3).fill(1),3)),e.toArray(this.instanceColor.array,t*3)}setMatrixAt(t,e){e.toArray(this.instanceMatrix.array,t*16)}setMorphAt(t,e){let n=e.morphTargetInfluences,r=n.length+1;this.morphTexture===null&&(this.morphTexture=new Cr(new Float32Array(r*this.count),r,this.count,Tl,Ci));let s=this.morphTexture.source.data.data,a=0;for(let h=0;h<n.length;h++)a+=n[h];let l=this.geometry.morphTargetsRelative?1:1-a,u=r*t;s[u]=l,s.set(n,u+1)}updateMorphTargets(){}dispose(){this.dispatchEvent({type:"dispose"}),this.morphTexture!==null&&(this.morphTexture.dispose(),this.morphTexture=null)}},Fu=new K,T1=new K,A1=new me,Gi=class{constructor(t=new K(1,0,0),e=0){this.isPlane=!0,this.normal=t,this.constant=e}set(t,e){return this.normal.copy(t),this.constant=e,this}setComponents(t,e,n,r){return this.normal.set(t,e,n),this.constant=r,this}setFromNormalAndCoplanarPoint(t,e){return this.normal.copy(t),this.constant=-e.dot(this.normal),this}setFromCoplanarPoints(t,e,n){let r=Fu.subVectors(n,e).cross(T1.subVectors(t,e)).normalize();return this.setFromNormalAndCoplanarPoint(r,t),this}copy(t){return this.normal.copy(t.normal),this.constant=t.constant,this}normalize(){let t=1/this.normal.length();return this.normal.multiplyScalar(t),this.constant*=t,this}negate(){return this.constant*=-1,this.normal.negate(),this}distanceToPoint(t){return this.normal.dot(t)+this.constant}distanceToSphere(t){return this.distanceToPoint(t.center)-t.radius}projectPoint(t,e){return e.copy(t).addScaledVector(this.normal,-this.distanceToPoint(t))}intersectLine(t,e){let n=t.delta(Fu),r=this.normal.dot(n);if(r===0)return this.distanceToPoint(t.start)===0?e.copy(t.start):null;let s=-(t.start.dot(this.normal)+this.constant)/r;return s<0||s>1?null:e.copy(t.start).addScaledVector(n,s)}intersectsLine(t){let e=this.distanceToPoint(t.start),n=this.distanceToPoint(t.end);return e<0&&n>0||n<0&&e>0}intersectsBox(t){return t.intersectsPlane(this)}intersectsSphere(t){return t.intersectsPlane(this)}coplanarPoint(t){return t.copy(this.normal).multiplyScalar(-this.constant)}applyMatrix4(t,e){let n=e||A1.getNormalMatrix(t),r=this.coplanarPoint(Fu).applyMatrix4(t),s=this.normal.applyMatrix3(n).normalize();return this.constant=-r.dot(s),this}translate(t){return this.constant-=t.dot(this.normal),this}equals(t){return t.normal.equals(this.normal)&&t.constant===this.constant}clone(){return new this.constructor().copy(this)}},rs=new cr,C1=new ge(.5,.5),Oc=new K,to=class{constructor(t=new Gi,e=new Gi,n=new Gi,r=new Gi,s=new Gi,a=new Gi){this.planes=[t,e,n,r,s,a]}set(t,e,n,r,s,a){let l=this.planes;return l[0].copy(t),l[1].copy(e),l[2].copy(n),l[3].copy(r),l[4].copy(s),l[5].copy(a),this}copy(t){let e=this.planes;for(let n=0;n<6;n++)e[n].copy(t.planes[n]);return this}setFromProjectionMatrix(t,e=bi,n=!1){let r=this.planes,s=t.elements,a=s[0],l=s[1],u=s[2],h=s[3],d=s[4],f=s[5],m=s[6],g=s[7],x=s[8],b=s[9],y=s[10],_=s[11],E=s[12],w=s[13],S=s[14],A=s[15];if(r[0].setComponents(h-a,g-d,_-x,A-E).normalize(),r[1].setComponents(h+a,g+d,_+x,A+E).normalize(),r[2].setComponents(h+l,g+f,_+b,A+w).normalize(),r[3].setComponents(h-l,g-f,_-b,A-w).normalize(),n)r[4].setComponents(u,m,y,S).normalize(),r[5].setComponents(h-u,g-m,_-y,A-S).normalize();else if(r[4].setComponents(h-u,g-m,_-y,A-S).normalize(),e===bi)r[5].setComponents(h+u,g+m,_+y,A+S).normalize();else if(e===Yo)r[5].setComponents(u,m,y,S).normalize();else throw new Error("THREE.Frustum.setFromProjectionMatrix(): Invalid coordinate system: "+e);return this}intersectsObject(t){if(t.boundingSphere!==void 0)t.boundingSphere===null&&t.computeBoundingSphere(),rs.copy(t.boundingSphere).applyMatrix4(t.matrixWorld);else{let e=t.geometry;e.boundingSphere===null&&e.computeBoundingSphere(),rs.copy(e.boundingSphere).applyMatrix4(t.matrixWorld)}return this.intersectsSphere(rs)}intersectsSprite(t){rs.center.set(0,0,0);let e=C1.distanceTo(t.center);return rs.radius=.7071067811865476+e,rs.applyMatrix4(t.matrixWorld),this.intersectsSphere(rs)}intersectsSphere(t){let e=this.planes,n=t.center,r=-t.radius;for(let s=0;s<6;s++)if(e[s].distanceToPoint(n)<r)return!1;return!0}intersectsBox(t){let e=this.planes;for(let n=0;n<6;n++){let r=e[n];if(Oc.x=r.normal.x>0?t.max.x:t.min.x,Oc.y=r.normal.y>0?t.max.y:t.min.y,Oc.z=r.normal.z>0?t.max.z:t.min.z,r.distanceToPoint(Oc)<0)return!1}return!0}containsPoint(t){let e=this.planes;for(let n=0;n<6;n++)if(e[n].distanceToPoint(t)<0)return!1;return!0}clone(){return new this.constructor().copy(this)}};var Kc=class extends qi{constructor(t){super(),this.isPointsMaterial=!0,this.type="PointsMaterial",this.color=new $t(16777215),this.map=null,this.alphaMap=null,this.size=1,this.sizeAttenuation=!0,this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.color.copy(t.color),this.map=t.map,this.alphaMap=t.alphaMap,this.size=t.size,this.sizeAttenuation=t.sizeAttenuation,this.fog=t.fog,this}},Yp=new Le,Hu=new Jo,kc=new cr,Bc=new K,Gu=class extends un{constructor(t=new Be,e=new Kc){super(),this.isPoints=!0,this.type="Points",this.geometry=t,this.material=e,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.updateMorphTargets()}copy(t,e){return super.copy(t,e),this.material=Array.isArray(t.material)?t.material.slice():t.material,this.geometry=t.geometry,this}raycast(t,e){let n=this.geometry,r=this.matrixWorld,s=t.params.Points.threshold,a=n.drawRange;if(n.boundingSphere===null&&n.computeBoundingSphere(),kc.copy(n.boundingSphere),kc.applyMatrix4(r),kc.radius+=s,t.ray.intersectsSphere(kc)===!1)return;Yp.copy(r).invert(),Hu.copy(t.ray).applyMatrix4(Yp);let l=s/((this.scale.x+this.scale.y+this.scale.z)/3),u=l*l,h=n.index,f=n.attributes.position;if(h!==null){let m=Math.max(0,a.start),g=Math.min(h.count,a.start+a.count);for(let x=m,b=g;x<b;x++){let y=h.getX(x);Bc.fromBufferAttribute(f,y),jp(Bc,y,u,r,t,e,this)}}else{let m=Math.max(0,a.start),g=Math.min(f.count,a.start+a.count);for(let x=m,b=g;x<b;x++)Bc.fromBufferAttribute(f,x),jp(Bc,x,u,r,t,e,this)}}updateMorphTargets(){let e=this.geometry.morphAttributes,n=Object.keys(e);if(n.length>0){let r=e[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let s=0,a=r.length;s<a;s++){let l=r[s].name||String(s);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=s}}}}};function jp(i,t,e,n,r,s,a){let l=Hu.distanceSqToPoint(i);if(l<e){let u=new K;Hu.closestPointToPoint(i,u),u.applyMatrix4(n);let h=r.ray.origin.distanceTo(u);if(h<r.near||h>r.far)return;s.push({distance:h,distanceToRay:Math.sqrt(l),point:u,index:t,face:null,faceIndex:null,barycoord:null,object:a})}}var oa=class extends An{constructor(t,e,n,r,s,a,l,u,h){super(t,e,n,r,s,a,l,u,h),this.isCanvasTexture=!0,this.needsUpdate=!0}},aa=class extends An{constructor(t,e,n=Ir,r,s,a,l=Un,u=Un,h,d=Zs,f=1){if(d!==Zs&&d!==so)throw new Error("DepthTexture format must be either THREE.DepthFormat or THREE.DepthStencilFormat");let m={width:t,height:e,depth:f};super(m,r,s,a,l,u,d,n,h),this.isDepthTexture=!0,this.flipY=!1,this.generateMipmaps=!1,this.compareFunction=null}copy(t){return super.copy(t),this.source=new Ks(Object.assign({},t.image)),this.compareFunction=t.compareFunction,this}toJSON(t){let e=super.toJSON(t);return this.compareFunction!==null&&(e.compareFunction=this.compareFunction),e}},ca=class extends An{constructor(t=null){super(),this.sourceTexture=t,this.isExternalTexture=!0}copy(t){return super.copy(t),this.sourceTexture=t.sourceTexture,this}};var Wu=class i extends Be{constructor(t=1,e=32,n=0,r=Math.PI*2){super(),this.type="CircleGeometry",this.parameters={radius:t,segments:e,thetaStart:n,thetaLength:r},e=Math.max(3,e);let s=[],a=[],l=[],u=[],h=new K,d=new ge;a.push(0,0,0),l.push(0,0,1),u.push(.5,.5);for(let f=0,m=3;f<=e;f++,m+=3){let g=n+f/e*r;h.x=t*Math.cos(g),h.y=t*Math.sin(g),a.push(h.x,h.y,h.z),l.push(0,0,1),d.x=(a[m]/t+1)/2,d.y=(a[m+1]/t+1)/2,u.push(d.x,d.y)}for(let f=1;f<=e;f++)s.push(f,f+1,0);this.setIndex(s),this.setAttribute("position",new ue(a,3)),this.setAttribute("normal",new ue(l,3)),this.setAttribute("uv",new ue(u,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radius,t.segments,t.thetaStart,t.thetaLength)}},ls=class i extends Be{constructor(t=1,e=1,n=1,r=32,s=1,a=!1,l=0,u=Math.PI*2){super(),this.type="CylinderGeometry",this.parameters={radiusTop:t,radiusBottom:e,height:n,radialSegments:r,heightSegments:s,openEnded:a,thetaStart:l,thetaLength:u};let h=this;r=Math.floor(r),s=Math.floor(s);let d=[],f=[],m=[],g=[],x=0,b=[],y=n/2,_=0;E(),a===!1&&(t>0&&w(!0),e>0&&w(!1)),this.setIndex(d),this.setAttribute("position",new ue(f,3)),this.setAttribute("normal",new ue(m,3)),this.setAttribute("uv",new ue(g,2));function E(){let S=new K,A=new K,R=0,N=(e-t)/n;for(let I=0;I<=s;I++){let P=[],C=I/s,z=C*(e-t)+t;for(let L=0;L<=r;L++){let X=L/r,B=X*u+l,q=Math.sin(B),W=Math.cos(B);A.x=z*q,A.y=-C*n+y,A.z=z*W,f.push(A.x,A.y,A.z),S.set(q,N,W).normalize(),m.push(S.x,S.y,S.z),g.push(X,1-C),P.push(x++)}b.push(P)}for(let I=0;I<r;I++)for(let P=0;P<s;P++){let C=b[P][I],z=b[P+1][I],L=b[P+1][I+1],X=b[P][I+1];(t>0||P!==0)&&(d.push(C,z,X),R+=3),(e>0||P!==s-1)&&(d.push(z,L,X),R+=3)}h.addGroup(_,R,0),_+=R}function w(S){let A=x,R=new ge,N=new K,I=0,P=S===!0?t:e,C=S===!0?1:-1;for(let L=1;L<=r;L++)f.push(0,y*C,0),m.push(0,C,0),g.push(.5,.5),x++;let z=x;for(let L=0;L<=r;L++){let B=L/r*u+l,q=Math.cos(B),W=Math.sin(B);N.x=P*W,N.y=y*C,N.z=P*q,f.push(N.x,N.y,N.z),m.push(0,C,0),R.x=q*.5+.5,R.y=W*.5*C+.5,g.push(R.x,R.y),x++}for(let L=0;L<r;L++){let X=A+L,B=z+L;S===!0?d.push(B,B+1,X):d.push(B+1,B,X),I+=3}h.addGroup(_,I,S===!0?1:2),_+=I}}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radiusTop,t.radiusBottom,t.height,t.radialSegments,t.heightSegments,t.openEnded,t.thetaStart,t.thetaLength)}},la=class i extends ls{constructor(t=1,e=1,n=32,r=1,s=!1,a=0,l=Math.PI*2){super(0,t,e,n,r,s,a,l),this.type="ConeGeometry",this.parameters={radius:t,height:e,radialSegments:n,heightSegments:r,openEnded:s,thetaStart:a,thetaLength:l}}static fromJSON(t){return new i(t.radius,t.height,t.radialSegments,t.heightSegments,t.openEnded,t.thetaStart,t.thetaLength)}},ha=class i extends Be{constructor(t=[],e=[],n=1,r=0){super(),this.type="PolyhedronGeometry",this.parameters={vertices:t,indices:e,radius:n,detail:r};let s=[],a=[];l(r),h(n),d(),this.setAttribute("position",new ue(s,3)),this.setAttribute("normal",new ue(s.slice(),3)),this.setAttribute("uv",new ue(a,2)),r===0?this.computeVertexNormals():this.normalizeNormals();function l(E){let w=new K,S=new K,A=new K;for(let R=0;R<e.length;R+=3)g(e[R+0],w),g(e[R+1],S),g(e[R+2],A),u(w,S,A,E)}function u(E,w,S,A){let R=A+1,N=[];for(let I=0;I<=R;I++){N[I]=[];let P=E.clone().lerp(S,I/R),C=w.clone().lerp(S,I/R),z=R-I;for(let L=0;L<=z;L++)L===0&&I===R?N[I][L]=P:N[I][L]=P.clone().lerp(C,L/z)}for(let I=0;I<R;I++)for(let P=0;P<2*(R-I)-1;P++){let C=Math.floor(P/2);P%2===0?(m(N[I][C+1]),m(N[I+1][C]),m(N[I][C])):(m(N[I][C+1]),m(N[I+1][C+1]),m(N[I+1][C]))}}function h(E){let w=new K;for(let S=0;S<s.length;S+=3)w.x=s[S+0],w.y=s[S+1],w.z=s[S+2],w.normalize().multiplyScalar(E),s[S+0]=w.x,s[S+1]=w.y,s[S+2]=w.z}function d(){let E=new K;for(let w=0;w<s.length;w+=3){E.x=s[w+0],E.y=s[w+1],E.z=s[w+2];let S=y(E)/2/Math.PI+.5,A=_(E)/Math.PI+.5;a.push(S,1-A)}x(),f()}function f(){for(let E=0;E<a.length;E+=6){let w=a[E+0],S=a[E+2],A=a[E+4],R=Math.max(w,S,A),N=Math.min(w,S,A);R>.9&&N<.1&&(w<.2&&(a[E+0]+=1),S<.2&&(a[E+2]+=1),A<.2&&(a[E+4]+=1))}}function m(E){s.push(E.x,E.y,E.z)}function g(E,w){let S=E*3;w.x=t[S+0],w.y=t[S+1],w.z=t[S+2]}function x(){let E=new K,w=new K,S=new K,A=new K,R=new ge,N=new ge,I=new ge;for(let P=0,C=0;P<s.length;P+=9,C+=6){E.set(s[P+0],s[P+1],s[P+2]),w.set(s[P+3],s[P+4],s[P+5]),S.set(s[P+6],s[P+7],s[P+8]),R.set(a[C+0],a[C+1]),N.set(a[C+2],a[C+3]),I.set(a[C+4],a[C+5]),A.copy(E).add(w).add(S).divideScalar(3);let z=y(A);b(R,C+0,E,z),b(N,C+2,w,z),b(I,C+4,S,z)}}function b(E,w,S,A){A<0&&E.x===1&&(a[w]=E.x-1),S.x===0&&S.z===0&&(a[w]=A/2/Math.PI+.5)}function y(E){return Math.atan2(E.z,-E.x)}function _(E){return Math.atan2(-E.y,Math.sqrt(E.x*E.x+E.z*E.z))}}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.vertices,t.indices,t.radius,t.details)}},ua=class i extends ha{constructor(t=1,e=0){let n=(1+Math.sqrt(5))/2,r=1/n,s=[-1,-1,-1,-1,-1,1,-1,1,-1,-1,1,1,1,-1,-1,1,-1,1,1,1,-1,1,1,1,0,-r,-n,0,-r,n,0,r,-n,0,r,n,-r,-n,0,-r,n,0,r,-n,0,r,n,0,-n,0,-r,n,0,-r,-n,0,r,n,0,r],a=[3,11,7,3,7,15,3,15,13,7,19,17,7,17,6,7,6,15,17,4,8,17,8,10,17,10,6,8,0,16,8,16,2,8,2,10,0,12,1,0,1,18,0,18,16,6,10,2,6,2,13,6,13,15,2,16,18,2,18,3,2,3,13,18,1,9,18,9,11,18,11,3,4,14,12,4,12,0,4,0,8,11,9,5,11,5,19,11,19,7,19,5,14,19,14,4,19,4,17,1,12,14,1,14,5,1,5,9];super(s,a,t,e),this.type="DodecahedronGeometry",this.parameters={radius:t,detail:e}}static fromJSON(t){return new i(t.radius,t.detail)}};var fa=class i extends ha{constructor(t=1,e=0){let n=(1+Math.sqrt(5))/2,r=[-1,n,0,1,n,0,-1,-n,0,1,-n,0,0,-1,n,0,1,n,0,-1,-n,0,1,-n,n,0,-1,n,0,1,-n,0,-1,-n,0,1],s=[0,11,5,0,5,1,0,1,7,0,7,10,0,10,11,1,5,9,5,11,4,11,10,2,10,7,6,7,1,8,3,9,4,3,4,2,3,2,6,3,6,8,3,8,9,4,9,5,2,4,11,6,2,10,8,6,7,9,8,1];super(r,s,t,e),this.type="IcosahedronGeometry",this.parameters={radius:t,detail:e}}static fromJSON(t){return new i(t.radius,t.detail)}};var Ti=class i extends Be{constructor(t=1,e=1,n=1,r=1){super(),this.type="PlaneGeometry",this.parameters={width:t,height:e,widthSegments:n,heightSegments:r};let s=t/2,a=e/2,l=Math.floor(n),u=Math.floor(r),h=l+1,d=u+1,f=t/l,m=e/u,g=[],x=[],b=[],y=[];for(let _=0;_<d;_++){let E=_*m-a;for(let w=0;w<h;w++){let S=w*f-s;x.push(S,-E,0),b.push(0,0,1),y.push(w/l),y.push(1-_/u)}}for(let _=0;_<u;_++)for(let E=0;E<l;E++){let w=E+h*_,S=E+h*(_+1),A=E+1+h*(_+1),R=E+1+h*_;g.push(w,S,R),g.push(S,A,R)}this.setIndex(g),this.setAttribute("position",new ue(x,3)),this.setAttribute("normal",new ue(b,3)),this.setAttribute("uv",new ue(y,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.width,t.height,t.widthSegments,t.heightSegments)}},Xu=class i extends Be{constructor(t=.5,e=1,n=32,r=1,s=0,a=Math.PI*2){super(),this.type="RingGeometry",this.parameters={innerRadius:t,outerRadius:e,thetaSegments:n,phiSegments:r,thetaStart:s,thetaLength:a},n=Math.max(3,n),r=Math.max(1,r);let l=[],u=[],h=[],d=[],f=t,m=(e-t)/r,g=new K,x=new ge;for(let b=0;b<=r;b++){for(let y=0;y<=n;y++){let _=s+y/n*a;g.x=f*Math.cos(_),g.y=f*Math.sin(_),u.push(g.x,g.y,g.z),h.push(0,0,1),x.x=(g.x/e+1)/2,x.y=(g.y/e+1)/2,d.push(x.x,x.y)}f+=m}for(let b=0;b<r;b++){let y=b*(n+1);for(let _=0;_<n;_++){let E=_+y,w=E,S=E+n+1,A=E+n+2,R=E+1;l.push(w,S,R),l.push(S,A,R)}}this.setIndex(l),this.setAttribute("position",new ue(u,3)),this.setAttribute("normal",new ue(h,3)),this.setAttribute("uv",new ue(d,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.innerRadius,t.outerRadius,t.thetaSegments,t.phiSegments,t.thetaStart,t.thetaLength)}};var da=class i extends Be{constructor(t=1,e=32,n=16,r=0,s=Math.PI*2,a=0,l=Math.PI){super(),this.type="SphereGeometry",this.parameters={radius:t,widthSegments:e,heightSegments:n,phiStart:r,phiLength:s,thetaStart:a,thetaLength:l},e=Math.max(3,Math.floor(e)),n=Math.max(2,Math.floor(n));let u=Math.min(a+l,Math.PI),h=0,d=[],f=new K,m=new K,g=[],x=[],b=[],y=[];for(let _=0;_<=n;_++){let E=[],w=_/n,S=0;_===0&&a===0?S=.5/e:_===n&&u===Math.PI&&(S=-.5/e);for(let A=0;A<=e;A++){let R=A/e;f.x=-t*Math.cos(r+R*s)*Math.sin(a+w*l),f.y=t*Math.cos(a+w*l),f.z=t*Math.sin(r+R*s)*Math.sin(a+w*l),x.push(f.x,f.y,f.z),m.copy(f).normalize(),b.push(m.x,m.y,m.z),y.push(R+S,1-w),E.push(h++)}d.push(E)}for(let _=0;_<n;_++)for(let E=0;E<e;E++){let w=d[_][E+1],S=d[_][E],A=d[_+1][E],R=d[_+1][E+1];(_!==0||a>0)&&g.push(w,S,R),(_!==n-1||u<Math.PI)&&g.push(S,A,R)}this.setIndex(g),this.setAttribute("position",new ue(x,3)),this.setAttribute("normal",new ue(b,3)),this.setAttribute("uv",new ue(y,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radius,t.widthSegments,t.heightSegments,t.phiStart,t.phiLength,t.thetaStart,t.thetaLength)}};var qu=class i extends Be{constructor(t=1,e=.4,n=12,r=48,s=Math.PI*2){super(),this.type="TorusGeometry",this.parameters={radius:t,tube:e,radialSegments:n,tubularSegments:r,arc:s},n=Math.floor(n),r=Math.floor(r);let a=[],l=[],u=[],h=[],d=new K,f=new K,m=new K;for(let g=0;g<=n;g++)for(let x=0;x<=r;x++){let b=x/r*s,y=g/n*Math.PI*2;f.x=(t+e*Math.cos(y))*Math.cos(b),f.y=(t+e*Math.cos(y))*Math.sin(b),f.z=e*Math.sin(y),l.push(f.x,f.y,f.z),d.x=t*Math.cos(b),d.y=t*Math.sin(b),m.subVectors(f,d).normalize(),u.push(m.x,m.y,m.z),h.push(x/r),h.push(g/n)}for(let g=1;g<=n;g++)for(let x=1;x<=r;x++){let b=(r+1)*g+x-1,y=(r+1)*(g-1)+x-1,_=(r+1)*(g-1)+x,E=(r+1)*g+x;a.push(b,y,E),a.push(y,_,E)}this.setIndex(a),this.setAttribute("position",new ue(l,3)),this.setAttribute("normal",new ue(u,3)),this.setAttribute("uv",new ue(h,2))}copy(t){return super.copy(t),this.parameters=Object.assign({},t.parameters),this}static fromJSON(t){return new i(t.radius,t.tube,t.radialSegments,t.tubularSegments,t.arc)}};var $u=class extends qi{constructor(t){super(),this.isMeshStandardMaterial=!0,this.type="MeshStandardMaterial",this.defines={STANDARD:""},this.color=new $t(16777215),this.roughness=1,this.metalness=0,this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new $t(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=rh,this.normalScale=new ge(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.roughnessMap=null,this.metalnessMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Cn,this.envMapIntensity=1,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.defines={STANDARD:""},this.color.copy(t.color),this.roughness=t.roughness,this.metalness=t.metalness,this.map=t.map,this.lightMap=t.lightMap,this.lightMapIntensity=t.lightMapIntensity,this.aoMap=t.aoMap,this.aoMapIntensity=t.aoMapIntensity,this.emissive.copy(t.emissive),this.emissiveMap=t.emissiveMap,this.emissiveIntensity=t.emissiveIntensity,this.bumpMap=t.bumpMap,this.bumpScale=t.bumpScale,this.normalMap=t.normalMap,this.normalMapType=t.normalMapType,this.normalScale.copy(t.normalScale),this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this.roughnessMap=t.roughnessMap,this.metalnessMap=t.metalnessMap,this.alphaMap=t.alphaMap,this.envMap=t.envMap,this.envMapRotation.copy(t.envMapRotation),this.envMapIntensity=t.envMapIntensity,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.wireframeLinecap=t.wireframeLinecap,this.wireframeLinejoin=t.wireframeLinejoin,this.flatShading=t.flatShading,this.fog=t.fog,this}};var yn=class extends qi{constructor(t){super(),this.isMeshLambertMaterial=!0,this.type="MeshLambertMaterial",this.color=new $t(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new $t(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=rh,this.normalScale=new ge(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Cn,this.combine=yl,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(t)}copy(t){return super.copy(t),this.color.copy(t.color),this.map=t.map,this.lightMap=t.lightMap,this.lightMapIntensity=t.lightMapIntensity,this.aoMap=t.aoMap,this.aoMapIntensity=t.aoMapIntensity,this.emissive.copy(t.emissive),this.emissiveMap=t.emissiveMap,this.emissiveIntensity=t.emissiveIntensity,this.bumpMap=t.bumpMap,this.bumpScale=t.bumpScale,this.normalMap=t.normalMap,this.normalMapType=t.normalMapType,this.normalScale.copy(t.normalScale),this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this.specularMap=t.specularMap,this.alphaMap=t.alphaMap,this.envMap=t.envMap,this.envMapRotation.copy(t.envMapRotation),this.combine=t.combine,this.reflectivity=t.reflectivity,this.refractionRatio=t.refractionRatio,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this.wireframeLinecap=t.wireframeLinecap,this.wireframeLinejoin=t.wireframeLinejoin,this.flatShading=t.flatShading,this.fog=t.fog,this}},Qc=class extends qi{constructor(t){super(),this.isMeshDepthMaterial=!0,this.type="MeshDepthMaterial",this.depthPacking=Pm,this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.wireframe=!1,this.wireframeLinewidth=1,this.setValues(t)}copy(t){return super.copy(t),this.depthPacking=t.depthPacking,this.map=t.map,this.alphaMap=t.alphaMap,this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this.wireframe=t.wireframe,this.wireframeLinewidth=t.wireframeLinewidth,this}},tl=class extends qi{constructor(t){super(),this.isMeshDistanceMaterial=!0,this.type="MeshDistanceMaterial",this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.setValues(t)}copy(t){return super.copy(t),this.map=t.map,this.alphaMap=t.alphaMap,this.displacementMap=t.displacementMap,this.displacementScale=t.displacementScale,this.displacementBias=t.displacementBias,this}};function zc(i,t){return!i||i.constructor===t?i:typeof t.BYTES_PER_ELEMENT=="number"?new t(i):Array.prototype.slice.call(i)}function R1(i){return ArrayBuffer.isView(i)&&!(i instanceof DataView)}var hs=class{constructor(t,e,n,r){this.parameterPositions=t,this._cachedIndex=0,this.resultBuffer=r!==void 0?r:new e.constructor(n),this.sampleValues=e,this.valueSize=n,this.settings=null,this.DefaultSettings_={}}evaluate(t){let e=this.parameterPositions,n=this._cachedIndex,r=e[n],s=e[n-1];t:{e:{let a;n:{i:if(!(t<r)){for(let l=n+2;;){if(r===void 0){if(t<s)break i;return n=e.length,this._cachedIndex=n,this.copySampleValue_(n-1)}if(n===l)break;if(s=r,r=e[++n],t<r)break e}a=e.length;break n}if(!(t>=s)){let l=e[1];t<l&&(n=2,s=l);for(let u=n-2;;){if(s===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(n===u)break;if(r=s,s=e[--n-1],t>=s)break e}a=n,n=0;break n}break t}for(;n<a;){let l=n+a>>>1;t<e[l]?a=l:n=l+1}if(r=e[n],s=e[n-1],s===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(r===void 0)return n=e.length,this._cachedIndex=n,this.copySampleValue_(n-1)}this._cachedIndex=n,this.intervalChanged_(n,s,r)}return this.interpolate_(n,s,t,r)}getSettings_(){return this.settings||this.DefaultSettings_}copySampleValue_(t){let e=this.resultBuffer,n=this.sampleValues,r=this.valueSize,s=t*r;for(let a=0;a!==r;++a)e[a]=n[s+a];return e}interpolate_(){throw new Error("call to abstract method")}intervalChanged_(){}},el=class extends hs{constructor(t,e,n,r){super(t,e,n,r),this._weightPrev=-0,this._offsetPrev=-0,this._weightNext=-0,this._offsetNext=-0,this.DefaultSettings_={endingStart:Nu,endingEnd:Nu}}intervalChanged_(t,e,n){let r=this.parameterPositions,s=t-2,a=t+1,l=r[s],u=r[a];if(l===void 0)switch(this.getSettings_().endingStart){case Ou:s=t,l=2*e-n;break;case ku:s=r.length-2,l=e+r[s]-r[s+1];break;default:s=t,l=n}if(u===void 0)switch(this.getSettings_().endingEnd){case Ou:a=t,u=2*n-e;break;case ku:a=1,u=n+r[1]-r[0];break;default:a=t-1,u=e}let h=(n-e)*.5,d=this.valueSize;this._weightPrev=h/(e-l),this._weightNext=h/(u-n),this._offsetPrev=s*d,this._offsetNext=a*d}interpolate_(t,e,n,r){let s=this.resultBuffer,a=this.sampleValues,l=this.valueSize,u=t*l,h=u-l,d=this._offsetPrev,f=this._offsetNext,m=this._weightPrev,g=this._weightNext,x=(n-e)/(r-e),b=x*x,y=b*x,_=-m*y+2*m*b-m*x,E=(1+m)*y+(-1.5-2*m)*b+(-.5+m)*x+1,w=(-1-g)*y+(1.5+g)*b+.5*x,S=g*y-g*b;for(let A=0;A!==l;++A)s[A]=_*a[d+A]+E*a[h+A]+w*a[u+A]+S*a[f+A];return s}},nl=class extends hs{constructor(t,e,n,r){super(t,e,n,r)}interpolate_(t,e,n,r){let s=this.resultBuffer,a=this.sampleValues,l=this.valueSize,u=t*l,h=u-l,d=(n-e)/(r-e),f=1-d;for(let m=0;m!==l;++m)s[m]=a[h+m]*f+a[u+m]*d;return s}},il=class extends hs{constructor(t,e,n,r){super(t,e,n,r)}interpolate_(t){return this.copySampleValue_(t-1)}},$n=class{constructor(t,e,n,r){if(t===void 0)throw new Error("THREE.KeyframeTrack: track name is undefined");if(e===void 0||e.length===0)throw new Error("THREE.KeyframeTrack: no keyframes in track named "+t);this.name=t,this.times=zc(e,this.TimeBufferType),this.values=zc(n,this.ValueBufferType),this.setInterpolation(r||this.DefaultInterpolation)}static toJSON(t){let e=t.constructor,n;if(e.toJSON!==this.toJSON)n=e.toJSON(t);else{n={name:t.name,times:zc(t.times,Array),values:zc(t.values,Array)};let r=t.getInterpolation();r!==t.DefaultInterpolation&&(n.interpolation=r)}return n.type=t.ValueTypeName,n}InterpolantFactoryMethodDiscrete(t){return new il(this.times,this.values,this.getValueSize(),t)}InterpolantFactoryMethodLinear(t){return new nl(this.times,this.values,this.getValueSize(),t)}InterpolantFactoryMethodSmooth(t){return new el(this.times,this.values,this.getValueSize(),t)}setInterpolation(t){let e;switch(t){case qo:e=this.InterpolantFactoryMethodDiscrete;break;case Xc:e=this.InterpolantFactoryMethodLinear;break;case Vc:e=this.InterpolantFactoryMethodSmooth;break}if(e===void 0){let n="unsupported interpolation for "+this.ValueTypeName+" keyframe track named "+this.name;if(this.createInterpolant===void 0)if(t!==this.DefaultInterpolation)this.setInterpolation(this.DefaultInterpolation);else throw new Error(n);return console.warn("THREE.KeyframeTrack:",n),this}return this.createInterpolant=e,this}getInterpolation(){switch(this.createInterpolant){case this.InterpolantFactoryMethodDiscrete:return qo;case this.InterpolantFactoryMethodLinear:return Xc;case this.InterpolantFactoryMethodSmooth:return Vc}}getValueSize(){return this.values.length/this.times.length}shift(t){if(t!==0){let e=this.times;for(let n=0,r=e.length;n!==r;++n)e[n]+=t}return this}scale(t){if(t!==1){let e=this.times;for(let n=0,r=e.length;n!==r;++n)e[n]*=t}return this}trim(t,e){let n=this.times,r=n.length,s=0,a=r-1;for(;s!==r&&n[s]<t;)++s;for(;a!==-1&&n[a]>e;)--a;if(++a,s!==0||a!==r){s>=a&&(a=Math.max(a,1),s=a-1);let l=this.getValueSize();this.times=n.slice(s,a),this.values=this.values.slice(s*l,a*l)}return this}validate(){let t=!0,e=this.getValueSize();e-Math.floor(e)!==0&&(console.error("THREE.KeyframeTrack: Invalid value size in track.",this),t=!1);let n=this.times,r=this.values,s=n.length;s===0&&(console.error("THREE.KeyframeTrack: Track is empty.",this),t=!1);let a=null;for(let l=0;l!==s;l++){let u=n[l];if(typeof u=="number"&&isNaN(u)){console.error("THREE.KeyframeTrack: Time is not a valid number.",this,l,u),t=!1;break}if(a!==null&&a>u){console.error("THREE.KeyframeTrack: Out of order keys.",this,l,u,a),t=!1;break}a=u}if(r!==void 0&&R1(r))for(let l=0,u=r.length;l!==u;++l){let h=r[l];if(isNaN(h)){console.error("THREE.KeyframeTrack: Value is not a valid number.",this,l,h),t=!1;break}}return t}optimize(){let t=this.times.slice(),e=this.values.slice(),n=this.getValueSize(),r=this.getInterpolation()===Vc,s=t.length-1,a=1;for(let l=1;l<s;++l){let u=!1,h=t[l],d=t[l+1];if(h!==d&&(l!==1||h!==t[0]))if(r)u=!0;else{let f=l*n,m=f-n,g=f+n;for(let x=0;x!==n;++x){let b=e[f+x];if(b!==e[m+x]||b!==e[g+x]){u=!0;break}}}if(u){if(l!==a){t[a]=t[l];let f=l*n,m=a*n;for(let g=0;g!==n;++g)e[m+g]=e[f+g]}++a}}if(s>0){t[a]=t[s];for(let l=s*n,u=a*n,h=0;h!==n;++h)e[u+h]=e[l+h];++a}return a!==t.length?(this.times=t.slice(0,a),this.values=e.slice(0,a*n)):(this.times=t,this.values=e),this}clone(){let t=this.times.slice(),e=this.values.slice(),n=this.constructor,r=new n(this.name,t,e);return r.createInterpolant=this.createInterpolant,r}};$n.prototype.ValueTypeName="";$n.prototype.TimeBufferType=Float32Array;$n.prototype.ValueBufferType=Float32Array;$n.prototype.DefaultInterpolation=Xc;var Rr=class extends $n{constructor(t,e,n){super(t,e,n)}};Rr.prototype.ValueTypeName="bool";Rr.prototype.ValueBufferType=Array;Rr.prototype.DefaultInterpolation=qo;Rr.prototype.InterpolantFactoryMethodLinear=void 0;Rr.prototype.InterpolantFactoryMethodSmooth=void 0;var rl=class extends $n{constructor(t,e,n,r){super(t,e,n,r)}};rl.prototype.ValueTypeName="color";var sl=class extends $n{constructor(t,e,n,r){super(t,e,n,r)}};sl.prototype.ValueTypeName="number";var ol=class extends hs{constructor(t,e,n,r){super(t,e,n,r)}interpolate_(t,e,n,r){let s=this.resultBuffer,a=this.sampleValues,l=this.valueSize,u=(n-e)/(r-e),h=t*l;for(let d=h+l;h!==d;h+=4)si.slerpFlat(s,0,a,h-l,a,h,u);return s}},pa=class extends $n{constructor(t,e,n,r){super(t,e,n,r)}InterpolantFactoryMethodLinear(t){return new ol(this.times,this.values,this.getValueSize(),t)}};pa.prototype.ValueTypeName="quaternion";pa.prototype.InterpolantFactoryMethodSmooth=void 0;var Pr=class extends $n{constructor(t,e,n){super(t,e,n)}};Pr.prototype.ValueTypeName="string";Pr.prototype.ValueBufferType=Array;Pr.prototype.DefaultInterpolation=qo;Pr.prototype.InterpolantFactoryMethodLinear=void 0;Pr.prototype.InterpolantFactoryMethodSmooth=void 0;var al=class extends $n{constructor(t,e,n,r){super(t,e,n,r)}};al.prototype.ValueTypeName="vector";var cl=class{constructor(t,e,n){let r=this,s=!1,a=0,l=0,u,h=[];this.onStart=void 0,this.onLoad=t,this.onProgress=e,this.onError=n,this.abortController=new AbortController,this.itemStart=function(d){l++,s===!1&&r.onStart!==void 0&&r.onStart(d,a,l),s=!0},this.itemEnd=function(d){a++,r.onProgress!==void 0&&r.onProgress(d,a,l),a===l&&(s=!1,r.onLoad!==void 0&&r.onLoad())},this.itemError=function(d){r.onError!==void 0&&r.onError(d)},this.resolveURL=function(d){return u?u(d):d},this.setURLModifier=function(d){return u=d,this},this.addHandler=function(d,f){return h.push(d,f),this},this.removeHandler=function(d){let f=h.indexOf(d);return f!==-1&&h.splice(f,2),this},this.getHandler=function(d){for(let f=0,m=h.length;f<m;f+=2){let g=h[f],x=h[f+1];if(g.global&&(g.lastIndex=0),g.test(d))return x}return null},this.abort=function(){return this.abortController.abort(),this.abortController=new AbortController,this}}},Wm=new cl,ll=class{constructor(t){this.manager=t!==void 0?t:Wm,this.crossOrigin="anonymous",this.withCredentials=!1,this.path="",this.resourcePath="",this.requestHeader={}}load(){}loadAsync(t,e){let n=this;return new Promise(function(r,s){n.load(t,r,e,s)})}parse(){}setCrossOrigin(t){return this.crossOrigin=t,this}setWithCredentials(t){return this.withCredentials=t,this}setPath(t){return this.path=t,this}setResourcePath(t){return this.resourcePath=t,this}setRequestHeader(t){return this.requestHeader=t,this}abort(){return this}};ll.DEFAULT_MATERIAL_NAME="__DEFAULT";var eo=class extends un{constructor(t,e=1){super(),this.isLight=!0,this.type="Light",this.color=new $t(t),this.intensity=e}dispose(){}copy(t,e){return super.copy(t,e),this.color.copy(t.color),this.intensity=t.intensity,this}toJSON(t){let e=super.toJSON(t);return e.object.color=this.color.getHex(),e.object.intensity=this.intensity,this.groundColor!==void 0&&(e.object.groundColor=this.groundColor.getHex()),this.distance!==void 0&&(e.object.distance=this.distance),this.angle!==void 0&&(e.object.angle=this.angle),this.decay!==void 0&&(e.object.decay=this.decay),this.penumbra!==void 0&&(e.object.penumbra=this.penumbra),this.shadow!==void 0&&(e.object.shadow=this.shadow.toJSON()),this.target!==void 0&&(e.object.target=this.target.uuid),e}},ma=class extends eo{constructor(t,e,n){super(t,n),this.isHemisphereLight=!0,this.type="HemisphereLight",this.position.copy(un.DEFAULT_UP),this.updateMatrix(),this.groundColor=new $t(e)}copy(t,e){return super.copy(t,e),this.groundColor.copy(t.groundColor),this}},Lu=new Le,Zp=new K,Jp=new K,hl=class{constructor(t){this.camera=t,this.intensity=1,this.bias=0,this.normalBias=0,this.radius=1,this.blurSamples=8,this.mapSize=new ge(512,512),this.mapType=Ai,this.map=null,this.mapPass=null,this.matrix=new Le,this.autoUpdate=!0,this.needsUpdate=!1,this._frustum=new to,this._frameExtents=new ge(1,1),this._viewportCount=1,this._viewports=[new De(0,0,1,1)]}getViewportCount(){return this._viewportCount}getFrustum(){return this._frustum}updateMatrices(t){let e=this.camera,n=this.matrix;Zp.setFromMatrixPosition(t.matrixWorld),e.position.copy(Zp),Jp.setFromMatrixPosition(t.target.matrixWorld),e.lookAt(Jp),e.updateMatrixWorld(),Lu.multiplyMatrices(e.projectionMatrix,e.matrixWorldInverse),this._frustum.setFromProjectionMatrix(Lu,e.coordinateSystem,e.reversedDepth),e.reversedDepth?n.set(.5,0,0,.5,0,.5,0,.5,0,0,1,0,0,0,0,1):n.set(.5,0,0,.5,0,.5,0,.5,0,0,.5,.5,0,0,0,1),n.multiply(Lu)}getViewport(t){return this._viewports[t]}getFrameExtents(){return this._frameExtents}dispose(){this.map&&this.map.dispose(),this.mapPass&&this.mapPass.dispose()}copy(t){return this.camera=t.camera.clone(),this.intensity=t.intensity,this.bias=t.bias,this.radius=t.radius,this.autoUpdate=t.autoUpdate,this.needsUpdate=t.needsUpdate,this.normalBias=t.normalBias,this.blurSamples=t.blurSamples,this.mapSize.copy(t.mapSize),this}clone(){return new this.constructor().copy(this)}toJSON(){let t={};return this.intensity!==1&&(t.intensity=this.intensity),this.bias!==0&&(t.bias=this.bias),this.normalBias!==0&&(t.normalBias=this.normalBias),this.radius!==1&&(t.radius=this.radius),(this.mapSize.x!==512||this.mapSize.y!==512)&&(t.mapSize=this.mapSize.toArray()),t.camera=this.camera.toJSON(!1).object,delete t.camera.matrix,t}};var Kp=new Le,Xo=new K,Uu=new K,Yu=class extends hl{constructor(){super(new En(90,1,.5,500)),this.isPointLightShadow=!0,this._frameExtents=new ge(4,2),this._viewportCount=6,this._viewports=[new De(2,1,1,1),new De(0,1,1,1),new De(3,1,1,1),new De(1,1,1,1),new De(3,0,1,1),new De(1,0,1,1)],this._cubeDirections=[new K(1,0,0),new K(-1,0,0),new K(0,0,1),new K(0,0,-1),new K(0,1,0),new K(0,-1,0)],this._cubeUps=[new K(0,1,0),new K(0,1,0),new K(0,1,0),new K(0,1,0),new K(0,0,1),new K(0,0,-1)]}updateMatrices(t,e=0){let n=this.camera,r=this.matrix,s=t.distance||n.far;s!==n.far&&(n.far=s,n.updateProjectionMatrix()),Xo.setFromMatrixPosition(t.matrixWorld),n.position.copy(Xo),Uu.copy(n.position),Uu.add(this._cubeDirections[e]),n.up.copy(this._cubeUps[e]),n.lookAt(Uu),n.updateMatrixWorld(),r.makeTranslation(-Xo.x,-Xo.y,-Xo.z),Kp.multiplyMatrices(n.projectionMatrix,n.matrixWorldInverse),this._frustum.setFromProjectionMatrix(Kp,n.coordinateSystem,n.reversedDepth)}},ju=class extends eo{constructor(t,e,n=0,r=2){super(t,e),this.isPointLight=!0,this.type="PointLight",this.distance=n,this.decay=r,this.shadow=new Yu}get power(){return this.intensity*4*Math.PI}set power(t){this.intensity=t/(4*Math.PI)}dispose(){this.shadow.dispose()}copy(t,e){return super.copy(t,e),this.distance=t.distance,this.decay=t.decay,this.shadow=t.shadow.clone(),this}},ga=class extends ea{constructor(t=-1,e=1,n=1,r=-1,s=.1,a=2e3){super(),this.isOrthographicCamera=!0,this.type="OrthographicCamera",this.zoom=1,this.view=null,this.left=t,this.right=e,this.top=n,this.bottom=r,this.near=s,this.far=a,this.updateProjectionMatrix()}copy(t,e){return super.copy(t,e),this.left=t.left,this.right=t.right,this.top=t.top,this.bottom=t.bottom,this.near=t.near,this.far=t.far,this.zoom=t.zoom,this.view=t.view===null?null:Object.assign({},t.view),this}setViewOffset(t,e,n,r,s,a){this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=t,this.view.fullHeight=e,this.view.offsetX=n,this.view.offsetY=r,this.view.width=s,this.view.height=a,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let t=(this.right-this.left)/(2*this.zoom),e=(this.top-this.bottom)/(2*this.zoom),n=(this.right+this.left)/2,r=(this.top+this.bottom)/2,s=n-t,a=n+t,l=r+e,u=r-e;if(this.view!==null&&this.view.enabled){let h=(this.right-this.left)/this.view.fullWidth/this.zoom,d=(this.top-this.bottom)/this.view.fullHeight/this.zoom;s+=h*this.view.offsetX,a=s+h*this.view.width,l-=d*this.view.offsetY,u=l-d*this.view.height}this.projectionMatrix.makeOrthographic(s,a,l,u,this.near,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(t){let e=super.toJSON(t);return e.object.zoom=this.zoom,e.object.left=this.left,e.object.right=this.right,e.object.top=this.top,e.object.bottom=this.bottom,e.object.near=this.near,e.object.far=this.far,this.view!==null&&(e.object.view=Object.assign({},this.view)),e}},Zu=class extends hl{constructor(){super(new ga(-5,5,5,-5,.5,500)),this.isDirectionalLightShadow=!0}},_a=class extends eo{constructor(t,e){super(t,e),this.isDirectionalLight=!0,this.type="DirectionalLight",this.position.copy(un.DEFAULT_UP),this.updateMatrix(),this.target=new un,this.shadow=new Zu}dispose(){this.shadow.dispose()}copy(t){return super.copy(t),this.target=t.target.clone(),this.shadow=t.shadow.clone(),this}};var ul=class extends En{constructor(t=[]){super(),this.isArrayCamera=!0,this.isMultiViewCamera=!1,this.cameras=t}};var gf="\\[\\]\\.:\\/",P1=new RegExp("["+gf+"]","g"),_f="[^"+gf+"]",I1="[^"+gf.replace("\\.","")+"]",D1=/((?:WC+[\/:])*)/.source.replace("WC",_f),F1=/(WCOD+)?/.source.replace("WCOD",I1),L1=/(?:\.(WC+)(?:\[(.+)\])?)?/.source.replace("WC",_f),U1=/\.(WC+)(?:\[(.+)\])?/.source.replace("WC",_f),N1=new RegExp("^"+D1+F1+L1+U1+"$"),O1=["material","materials","bones","map"],Ju=class{constructor(t,e,n){let r=n||ze.parseTrackName(e);this._targetGroup=t,this._bindings=t.subscribe_(e,r)}getValue(t,e){this.bind();let n=this._targetGroup.nCachedObjects_,r=this._bindings[n];r!==void 0&&r.getValue(t,e)}setValue(t,e){let n=this._bindings;for(let r=this._targetGroup.nCachedObjects_,s=n.length;r!==s;++r)n[r].setValue(t,e)}bind(){let t=this._bindings;for(let e=this._targetGroup.nCachedObjects_,n=t.length;e!==n;++e)t[e].bind()}unbind(){let t=this._bindings;for(let e=this._targetGroup.nCachedObjects_,n=t.length;e!==n;++e)t[e].unbind()}},ze=class i{constructor(t,e,n){this.path=e,this.parsedPath=n||i.parseTrackName(e),this.node=i.findNode(t,this.parsedPath.nodeName),this.rootNode=t,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}static create(t,e,n){return t&&t.isAnimationObjectGroup?new i.Composite(t,e,n):new i(t,e,n)}static sanitizeNodeName(t){return t.replace(/\s/g,"_").replace(P1,"")}static parseTrackName(t){let e=N1.exec(t);if(e===null)throw new Error("PropertyBinding: Cannot parse trackName: "+t);let n={nodeName:e[2],objectName:e[3],objectIndex:e[4],propertyName:e[5],propertyIndex:e[6]},r=n.nodeName&&n.nodeName.lastIndexOf(".");if(r!==void 0&&r!==-1){let s=n.nodeName.substring(r+1);O1.indexOf(s)!==-1&&(n.nodeName=n.nodeName.substring(0,r),n.objectName=s)}if(n.propertyName===null||n.propertyName.length===0)throw new Error("PropertyBinding: can not parse propertyName from trackName: "+t);return n}static findNode(t,e){if(e===void 0||e===""||e==="."||e===-1||e===t.name||e===t.uuid)return t;if(t.skeleton){let n=t.skeleton.getBoneByName(e);if(n!==void 0)return n}if(t.children){let n=function(s){for(let a=0;a<s.length;a++){let l=s[a];if(l.name===e||l.uuid===e)return l;let u=n(l.children);if(u)return u}return null},r=n(t.children);if(r)return r}return null}_getValue_unavailable(){}_setValue_unavailable(){}_getValue_direct(t,e){t[e]=this.targetObject[this.propertyName]}_getValue_array(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)t[e++]=n[r]}_getValue_arrayElement(t,e){t[e]=this.resolvedProperty[this.propertyIndex]}_getValue_toArray(t,e){this.resolvedProperty.toArray(t,e)}_setValue_direct(t,e){this.targetObject[this.propertyName]=t[e]}_setValue_direct_setNeedsUpdate(t,e){this.targetObject[this.propertyName]=t[e],this.targetObject.needsUpdate=!0}_setValue_direct_setMatrixWorldNeedsUpdate(t,e){this.targetObject[this.propertyName]=t[e],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_array(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=t[e++]}_setValue_array_setNeedsUpdate(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=t[e++];this.targetObject.needsUpdate=!0}_setValue_array_setMatrixWorldNeedsUpdate(t,e){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=t[e++];this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_arrayElement(t,e){this.resolvedProperty[this.propertyIndex]=t[e]}_setValue_arrayElement_setNeedsUpdate(t,e){this.resolvedProperty[this.propertyIndex]=t[e],this.targetObject.needsUpdate=!0}_setValue_arrayElement_setMatrixWorldNeedsUpdate(t,e){this.resolvedProperty[this.propertyIndex]=t[e],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_fromArray(t,e){this.resolvedProperty.fromArray(t,e)}_setValue_fromArray_setNeedsUpdate(t,e){this.resolvedProperty.fromArray(t,e),this.targetObject.needsUpdate=!0}_setValue_fromArray_setMatrixWorldNeedsUpdate(t,e){this.resolvedProperty.fromArray(t,e),this.targetObject.matrixWorldNeedsUpdate=!0}_getValue_unbound(t,e){this.bind(),this.getValue(t,e)}_setValue_unbound(t,e){this.bind(),this.setValue(t,e)}bind(){let t=this.node,e=this.parsedPath,n=e.objectName,r=e.propertyName,s=e.propertyIndex;if(t||(t=i.findNode(this.rootNode,e.nodeName),this.node=t),this.getValue=this._getValue_unavailable,this.setValue=this._setValue_unavailable,!t){console.warn("THREE.PropertyBinding: No target node found for track: "+this.path+".");return}if(n){let h=e.objectIndex;switch(n){case"materials":if(!t.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!t.material.materials){console.error("THREE.PropertyBinding: Can not bind to material.materials as node.material does not have a materials array.",this);return}t=t.material.materials;break;case"bones":if(!t.skeleton){console.error("THREE.PropertyBinding: Can not bind to bones as node does not have a skeleton.",this);return}t=t.skeleton.bones;for(let d=0;d<t.length;d++)if(t[d].name===h){h=d;break}break;case"map":if("map"in t){t=t.map;break}if(!t.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!t.material.map){console.error("THREE.PropertyBinding: Can not bind to material.map as node.material does not have a map.",this);return}t=t.material.map;break;default:if(t[n]===void 0){console.error("THREE.PropertyBinding: Can not bind to objectName of node undefined.",this);return}t=t[n]}if(h!==void 0){if(t[h]===void 0){console.error("THREE.PropertyBinding: Trying to bind to objectIndex of objectName, but is undefined.",this,t);return}t=t[h]}}let a=t[r];if(a===void 0){let h=e.nodeName;console.error("THREE.PropertyBinding: Trying to update property for track: "+h+"."+r+" but it wasn't found.",t);return}let l=this.Versioning.None;this.targetObject=t,t.isMaterial===!0?l=this.Versioning.NeedsUpdate:t.isObject3D===!0&&(l=this.Versioning.MatrixWorldNeedsUpdate);let u=this.BindingType.Direct;if(s!==void 0){if(r==="morphTargetInfluences"){if(!t.geometry){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.",this);return}if(!t.geometry.morphAttributes){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.morphAttributes.",this);return}t.morphTargetDictionary[s]!==void 0&&(s=t.morphTargetDictionary[s])}u=this.BindingType.ArrayElement,this.resolvedProperty=a,this.propertyIndex=s}else a.fromArray!==void 0&&a.toArray!==void 0?(u=this.BindingType.HasFromToArray,this.resolvedProperty=a):Array.isArray(a)?(u=this.BindingType.EntireArray,this.resolvedProperty=a):this.propertyName=r;this.getValue=this.GetterByBindingType[u],this.setValue=this.SetterByBindingTypeAndVersioning[u][l]}unbind(){this.node=null,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}};ze.Composite=Ju;ze.prototype.BindingType={Direct:0,EntireArray:1,ArrayElement:2,HasFromToArray:3};ze.prototype.Versioning={None:0,NeedsUpdate:1,MatrixWorldNeedsUpdate:2};ze.prototype.GetterByBindingType=[ze.prototype._getValue_direct,ze.prototype._getValue_array,ze.prototype._getValue_arrayElement,ze.prototype._getValue_toArray];ze.prototype.SetterByBindingTypeAndVersioning=[[ze.prototype._setValue_direct,ze.prototype._setValue_direct_setNeedsUpdate,ze.prototype._setValue_direct_setMatrixWorldNeedsUpdate],[ze.prototype._setValue_array,ze.prototype._setValue_array_setNeedsUpdate,ze.prototype._setValue_array_setMatrixWorldNeedsUpdate],[ze.prototype._setValue_arrayElement,ze.prototype._setValue_arrayElement_setNeedsUpdate,ze.prototype._setValue_arrayElement_setMatrixWorldNeedsUpdate],[ze.prototype._setValue_fromArray,ze.prototype._setValue_fromArray_setNeedsUpdate,ze.prototype._setValue_fromArray_setMatrixWorldNeedsUpdate]];var WT=new Float32Array(1);function vf(i,t,e,n){let r=k1(n);switch(e){case lf:return i*t;case Tl:return i*t/r.components*r.byteLength;case Al:return i*t/r.components*r.byteLength;case uf:return i*t*2/r.components*r.byteLength;case Cl:return i*t*2/r.components*r.byteLength;case hf:return i*t*3/r.components*r.byteLength;case xn:return i*t*4/r.components*r.byteLength;case Rl:return i*t*4/r.components*r.byteLength;case xa:case ba:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*8;case Sa:case Ma:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*16;case Il:case Fl:return Math.max(i,16)*Math.max(t,8)/4;case Pl:case Dl:return Math.max(i,8)*Math.max(t,8)/2;case Ll:case Ul:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*8;case Nl:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*16;case Ol:return Math.floor((i+3)/4)*Math.floor((t+3)/4)*16;case kl:return Math.floor((i+4)/5)*Math.floor((t+3)/4)*16;case Bl:return Math.floor((i+4)/5)*Math.floor((t+4)/5)*16;case zl:return Math.floor((i+5)/6)*Math.floor((t+4)/5)*16;case Vl:return Math.floor((i+5)/6)*Math.floor((t+5)/6)*16;case Hl:return Math.floor((i+7)/8)*Math.floor((t+4)/5)*16;case Gl:return Math.floor((i+7)/8)*Math.floor((t+5)/6)*16;case Wl:return Math.floor((i+7)/8)*Math.floor((t+7)/8)*16;case Xl:return Math.floor((i+9)/10)*Math.floor((t+4)/5)*16;case ql:return Math.floor((i+9)/10)*Math.floor((t+5)/6)*16;case $l:return Math.floor((i+9)/10)*Math.floor((t+7)/8)*16;case Yl:return Math.floor((i+9)/10)*Math.floor((t+9)/10)*16;case jl:return Math.floor((i+11)/12)*Math.floor((t+9)/10)*16;case Zl:return Math.floor((i+11)/12)*Math.floor((t+11)/12)*16;case Jl:case Kl:case Ql:return Math.ceil(i/4)*Math.ceil(t/4)*16;case th:case eh:return Math.ceil(i/4)*Math.ceil(t/4)*8;case nh:case ih:return Math.ceil(i/4)*Math.ceil(t/4)*16}throw new Error(`Unable to determine texture byte length for ${e} format.`)}function k1(i){switch(i){case Ai:case sf:return{byteLength:1,components:1};case no:case of:case io:return{byteLength:2,components:1};case wl:case El:return{byteLength:2,components:4};case Ir:case Ml:case Ci:return{byteLength:4,components:1};case af:case cf:return{byteLength:4,components:3}}throw new Error(`Unknown texture type ${i}.`)}typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("register",{detail:{revision:"180"}}));typeof window<"u"&&(window.__THREE__?console.warn("WARNING: Multiple instances of Three.js being imported."):window.__THREE__="180");function mg(){let i=null,t=!1,e=null,n=null;function r(s,a){e(s,a),n=i.requestAnimationFrame(r)}return{start:function(){t!==!0&&e!==null&&(n=i.requestAnimationFrame(r),t=!0)},stop:function(){i.cancelAnimationFrame(n),t=!1},setAnimationLoop:function(s){e=s},setContext:function(s){i=s}}}function z1(i){let t=new WeakMap;function e(l,u){let h=l.array,d=l.usage,f=h.byteLength,m=i.createBuffer();i.bindBuffer(u,m),i.bufferData(u,h,d),l.onUploadCallback();let g;if(h instanceof Float32Array)g=i.FLOAT;else if(typeof Float16Array<"u"&&h instanceof Float16Array)g=i.HALF_FLOAT;else if(h instanceof Uint16Array)l.isFloat16BufferAttribute?g=i.HALF_FLOAT:g=i.UNSIGNED_SHORT;else if(h instanceof Int16Array)g=i.SHORT;else if(h instanceof Uint32Array)g=i.UNSIGNED_INT;else if(h instanceof Int32Array)g=i.INT;else if(h instanceof Int8Array)g=i.BYTE;else if(h instanceof Uint8Array)g=i.UNSIGNED_BYTE;else if(h instanceof Uint8ClampedArray)g=i.UNSIGNED_BYTE;else throw new Error("THREE.WebGLAttributes: Unsupported buffer data format: "+h);return{buffer:m,type:g,bytesPerElement:h.BYTES_PER_ELEMENT,version:l.version,size:f}}function n(l,u,h){let d=u.array,f=u.updateRanges;if(i.bindBuffer(h,l),f.length===0)i.bufferSubData(h,0,d);else{f.sort((g,x)=>g.start-x.start);let m=0;for(let g=1;g<f.length;g++){let x=f[m],b=f[g];b.start<=x.start+x.count+1?x.count=Math.max(x.count,b.start+b.count-x.start):(++m,f[m]=b)}f.length=m+1;for(let g=0,x=f.length;g<x;g++){let b=f[g];i.bufferSubData(h,b.start*d.BYTES_PER_ELEMENT,d,b.start,b.count)}u.clearUpdateRanges()}u.onUploadCallback()}function r(l){return l.isInterleavedBufferAttribute&&(l=l.data),t.get(l)}function s(l){l.isInterleavedBufferAttribute&&(l=l.data);let u=t.get(l);u&&(i.deleteBuffer(u.buffer),t.delete(l))}function a(l,u){if(l.isInterleavedBufferAttribute&&(l=l.data),l.isGLBufferAttribute){let d=t.get(l);(!d||d.version<l.version)&&t.set(l,{buffer:l.buffer,type:l.type,bytesPerElement:l.elementSize,version:l.version});return}let h=t.get(l);if(h===void 0)t.set(l,e(l,u));else if(h.version<l.version){if(h.size!==l.array.byteLength)throw new Error("THREE.WebGLAttributes: The size of the buffer attribute's array buffer does not match the original size. Resizing buffer attributes is not supported.");n(h.buffer,l,u),h.version=l.version}}return{get:r,remove:s,update:a}}var V1=`#ifdef USE_ALPHAHASH
	if ( diffuseColor.a < getAlphaHashThreshold( vPosition ) ) discard;
#endif`,H1=`#ifdef USE_ALPHAHASH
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
#endif`,G1=`#ifdef USE_ALPHAMAP
	diffuseColor.a *= texture2D( alphaMap, vAlphaMapUv ).g;
#endif`,W1=`#ifdef USE_ALPHAMAP
	uniform sampler2D alphaMap;
#endif`,X1=`#ifdef USE_ALPHATEST
	#ifdef ALPHA_TO_COVERAGE
	diffuseColor.a = smoothstep( alphaTest, alphaTest + fwidth( diffuseColor.a ), diffuseColor.a );
	if ( diffuseColor.a == 0.0 ) discard;
	#else
	if ( diffuseColor.a < alphaTest ) discard;
	#endif
#endif`,q1=`#ifdef USE_ALPHATEST
	uniform float alphaTest;
#endif`,$1=`#ifdef USE_AOMAP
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
#endif`,Y1=`#ifdef USE_AOMAP
	uniform sampler2D aoMap;
	uniform float aoMapIntensity;
#endif`,j1=`#ifdef USE_BATCHING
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
#endif`,Z1=`#ifdef USE_BATCHING
	mat4 batchingMatrix = getBatchingMatrix( getIndirectIndex( gl_DrawID ) );
#endif`,J1=`vec3 transformed = vec3( position );
#ifdef USE_ALPHAHASH
	vPosition = vec3( position );
#endif`,K1=`vec3 objectNormal = vec3( normal );
#ifdef USE_TANGENT
	vec3 objectTangent = vec3( tangent.xyz );
#endif`,Q1=`float G_BlinnPhong_Implicit( ) {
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
} // validated`,tb=`#ifdef USE_IRIDESCENCE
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
#endif`,eb=`#ifdef USE_BUMPMAP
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
#endif`,nb=`#if NUM_CLIPPING_PLANES > 0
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
#endif`,ib=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
	uniform vec4 clippingPlanes[ NUM_CLIPPING_PLANES ];
#endif`,rb=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
#endif`,sb=`#if NUM_CLIPPING_PLANES > 0
	vClipPosition = - mvPosition.xyz;
#endif`,ob=`#if defined( USE_COLOR_ALPHA )
	diffuseColor *= vColor;
#elif defined( USE_COLOR )
	diffuseColor.rgb *= vColor;
#endif`,ab=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR )
	varying vec3 vColor;
#endif`,cb=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR ) || defined( USE_INSTANCING_COLOR ) || defined( USE_BATCHING_COLOR )
	varying vec3 vColor;
#endif`,lb=`#if defined( USE_COLOR_ALPHA )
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
#endif`,hb=`#define PI 3.141592653589793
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
} // validated`,ub=`#ifdef ENVMAP_TYPE_CUBE_UV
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
#endif`,fb=`vec3 transformedNormal = objectNormal;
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
#endif`,db=`#ifdef USE_DISPLACEMENTMAP
	uniform sampler2D displacementMap;
	uniform float displacementScale;
	uniform float displacementBias;
#endif`,pb=`#ifdef USE_DISPLACEMENTMAP
	transformed += normalize( objectNormal ) * ( texture2D( displacementMap, vDisplacementMapUv ).x * displacementScale + displacementBias );
#endif`,mb=`#ifdef USE_EMISSIVEMAP
	vec4 emissiveColor = texture2D( emissiveMap, vEmissiveMapUv );
	#ifdef DECODE_VIDEO_TEXTURE_EMISSIVE
		emissiveColor = sRGBTransferEOTF( emissiveColor );
	#endif
	totalEmissiveRadiance *= emissiveColor.rgb;
#endif`,gb=`#ifdef USE_EMISSIVEMAP
	uniform sampler2D emissiveMap;
#endif`,_b="gl_FragColor = linearToOutputTexel( gl_FragColor );",vb=`vec4 LinearTransferOETF( in vec4 value ) {
	return value;
}
vec4 sRGBTransferEOTF( in vec4 value ) {
	return vec4( mix( pow( value.rgb * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), value.rgb * 0.0773993808, vec3( lessThanEqual( value.rgb, vec3( 0.04045 ) ) ) ), value.a );
}
vec4 sRGBTransferOETF( in vec4 value ) {
	return vec4( mix( pow( value.rgb, vec3( 0.41666 ) ) * 1.055 - vec3( 0.055 ), value.rgb * 12.92, vec3( lessThanEqual( value.rgb, vec3( 0.0031308 ) ) ) ), value.a );
}`,yb=`#ifdef USE_ENVMAP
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
#endif`,xb=`#ifdef USE_ENVMAP
	uniform float envMapIntensity;
	uniform float flipEnvMap;
	uniform mat3 envMapRotation;
	#ifdef ENVMAP_TYPE_CUBE
		uniform samplerCube envMap;
	#else
		uniform sampler2D envMap;
	#endif
	
#endif`,bb=`#ifdef USE_ENVMAP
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
#endif`,Sb=`#ifdef USE_ENVMAP
	#if defined( USE_BUMPMAP ) || defined( USE_NORMALMAP ) || defined( PHONG ) || defined( LAMBERT )
		#define ENV_WORLDPOS
	#endif
	#ifdef ENV_WORLDPOS
		
		varying vec3 vWorldPosition;
	#else
		varying vec3 vReflect;
		uniform float refractionRatio;
	#endif
#endif`,Mb=`#ifdef USE_ENVMAP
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
#endif`,wb=`#ifdef USE_FOG
	vFogDepth = - mvPosition.z;
#endif`,Eb=`#ifdef USE_FOG
	varying float vFogDepth;
#endif`,Tb=`#ifdef USE_FOG
	#ifdef FOG_EXP2
		float fogFactor = 1.0 - exp( - fogDensity * fogDensity * vFogDepth * vFogDepth );
	#else
		float fogFactor = smoothstep( fogNear, fogFar, vFogDepth );
	#endif
	gl_FragColor.rgb = mix( gl_FragColor.rgb, fogColor, fogFactor );
#endif`,Ab=`#ifdef USE_FOG
	uniform vec3 fogColor;
	varying float vFogDepth;
	#ifdef FOG_EXP2
		uniform float fogDensity;
	#else
		uniform float fogNear;
		uniform float fogFar;
	#endif
#endif`,Cb=`#ifdef USE_GRADIENTMAP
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
}`,Rb=`#ifdef USE_LIGHTMAP
	uniform sampler2D lightMap;
	uniform float lightMapIntensity;
#endif`,Pb=`LambertMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularStrength = specularStrength;`,Ib=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Lambert`,Db=`uniform bool receiveShadow;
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
#endif`,Fb=`#ifdef USE_ENVMAP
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
#endif`,Lb=`ToonMaterial material;
material.diffuseColor = diffuseColor.rgb;`,Ub=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Toon`,Nb=`BlinnPhongMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularColor = specular;
material.specularShininess = shininess;
material.specularStrength = specularStrength;`,Ob=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_BlinnPhong`,kb=`PhysicalMaterial material;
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
#endif`,Bb=`struct PhysicalMaterial {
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
}`,zb=`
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
#endif`,Vb=`#if defined( RE_IndirectDiffuse )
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
#endif`,Hb=`#if defined( RE_IndirectDiffuse )
	RE_IndirectDiffuse( irradiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif
#if defined( RE_IndirectSpecular )
	RE_IndirectSpecular( radiance, iblIrradiance, clearcoatRadiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif`,Gb=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	gl_FragDepth = vIsPerspective == 0.0 ? gl_FragCoord.z : log2( vFragDepth ) * logDepthBufFC * 0.5;
#endif`,Wb=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	uniform float logDepthBufFC;
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,Xb=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,qb=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	vFragDepth = 1.0 + gl_Position.w;
	vIsPerspective = float( isPerspectiveMatrix( projectionMatrix ) );
#endif`,$b=`#ifdef USE_MAP
	vec4 sampledDiffuseColor = texture2D( map, vMapUv );
	#ifdef DECODE_VIDEO_TEXTURE
		sampledDiffuseColor = sRGBTransferEOTF( sampledDiffuseColor );
	#endif
	diffuseColor *= sampledDiffuseColor;
#endif`,Yb=`#ifdef USE_MAP
	uniform sampler2D map;
#endif`,jb=`#if defined( USE_MAP ) || defined( USE_ALPHAMAP )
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
#endif`,Zb=`#if defined( USE_POINTS_UV )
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
#endif`,Jb=`float metalnessFactor = metalness;
#ifdef USE_METALNESSMAP
	vec4 texelMetalness = texture2D( metalnessMap, vMetalnessMapUv );
	metalnessFactor *= texelMetalness.b;
#endif`,Kb=`#ifdef USE_METALNESSMAP
	uniform sampler2D metalnessMap;
#endif`,Qb=`#ifdef USE_INSTANCING_MORPH
	float morphTargetInfluences[ MORPHTARGETS_COUNT ];
	float morphTargetBaseInfluence = texelFetch( morphTexture, ivec2( 0, gl_InstanceID ), 0 ).r;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		morphTargetInfluences[i] =  texelFetch( morphTexture, ivec2( i + 1, gl_InstanceID ), 0 ).r;
	}
#endif`,tS=`#if defined( USE_MORPHCOLORS )
	vColor *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		#if defined( USE_COLOR_ALPHA )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ) * morphTargetInfluences[ i ];
		#elif defined( USE_COLOR )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ).rgb * morphTargetInfluences[ i ];
		#endif
	}
#endif`,eS=`#ifdef USE_MORPHNORMALS
	objectNormal *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) objectNormal += getMorph( gl_VertexID, i, 1 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,nS=`#ifdef USE_MORPHTARGETS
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
#endif`,iS=`#ifdef USE_MORPHTARGETS
	transformed *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) transformed += getMorph( gl_VertexID, i, 0 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,rS=`float faceDirection = gl_FrontFacing ? 1.0 : - 1.0;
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
vec3 nonPerturbedNormal = normal;`,sS=`#ifdef USE_NORMALMAP_OBJECTSPACE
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
#endif`,oS=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,aS=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,cS=`#ifndef FLAT_SHADED
	vNormal = normalize( transformedNormal );
	#ifdef USE_TANGENT
		vTangent = normalize( transformedTangent );
		vBitangent = normalize( cross( vNormal, vTangent ) * tangent.w );
	#endif
#endif`,lS=`#ifdef USE_NORMALMAP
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
#endif`,hS=`#ifdef USE_CLEARCOAT
	vec3 clearcoatNormal = nonPerturbedNormal;
#endif`,uS=`#ifdef USE_CLEARCOAT_NORMALMAP
	vec3 clearcoatMapN = texture2D( clearcoatNormalMap, vClearcoatNormalMapUv ).xyz * 2.0 - 1.0;
	clearcoatMapN.xy *= clearcoatNormalScale;
	clearcoatNormal = normalize( tbn2 * clearcoatMapN );
#endif`,fS=`#ifdef USE_CLEARCOATMAP
	uniform sampler2D clearcoatMap;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	uniform sampler2D clearcoatNormalMap;
	uniform vec2 clearcoatNormalScale;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	uniform sampler2D clearcoatRoughnessMap;
#endif`,dS=`#ifdef USE_IRIDESCENCEMAP
	uniform sampler2D iridescenceMap;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	uniform sampler2D iridescenceThicknessMap;
#endif`,pS=`#ifdef OPAQUE
diffuseColor.a = 1.0;
#endif
#ifdef USE_TRANSMISSION
diffuseColor.a *= material.transmissionAlpha;
#endif
gl_FragColor = vec4( outgoingLight, diffuseColor.a );`,mS=`vec3 packNormalToRGB( const in vec3 normal ) {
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
}`,gS=`#ifdef PREMULTIPLIED_ALPHA
	gl_FragColor.rgb *= gl_FragColor.a;
#endif`,_S=`vec4 mvPosition = vec4( transformed, 1.0 );
#ifdef USE_BATCHING
	mvPosition = batchingMatrix * mvPosition;
#endif
#ifdef USE_INSTANCING
	mvPosition = instanceMatrix * mvPosition;
#endif
mvPosition = modelViewMatrix * mvPosition;
gl_Position = projectionMatrix * mvPosition;`,vS=`#ifdef DITHERING
	gl_FragColor.rgb = dithering( gl_FragColor.rgb );
#endif`,yS=`#ifdef DITHERING
	vec3 dithering( vec3 color ) {
		float grid_position = rand( gl_FragCoord.xy );
		vec3 dither_shift_RGB = vec3( 0.25 / 255.0, -0.25 / 255.0, 0.25 / 255.0 );
		dither_shift_RGB = mix( 2.0 * dither_shift_RGB, -2.0 * dither_shift_RGB, grid_position );
		return color + dither_shift_RGB;
	}
#endif`,xS=`float roughnessFactor = roughness;
#ifdef USE_ROUGHNESSMAP
	vec4 texelRoughness = texture2D( roughnessMap, vRoughnessMapUv );
	roughnessFactor *= texelRoughness.g;
#endif`,bS=`#ifdef USE_ROUGHNESSMAP
	uniform sampler2D roughnessMap;
#endif`,SS=`#if NUM_SPOT_LIGHT_COORDS > 0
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
#endif`,MS=`#if NUM_SPOT_LIGHT_COORDS > 0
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
#endif`,wS=`#if ( defined( USE_SHADOWMAP ) && ( NUM_DIR_LIGHT_SHADOWS > 0 || NUM_POINT_LIGHT_SHADOWS > 0 ) ) || ( NUM_SPOT_LIGHT_COORDS > 0 )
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
#endif`,ES=`float getShadowMask() {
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
}`,TS=`#ifdef USE_SKINNING
	mat4 boneMatX = getBoneMatrix( skinIndex.x );
	mat4 boneMatY = getBoneMatrix( skinIndex.y );
	mat4 boneMatZ = getBoneMatrix( skinIndex.z );
	mat4 boneMatW = getBoneMatrix( skinIndex.w );
#endif`,AS=`#ifdef USE_SKINNING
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
#endif`,CS=`#ifdef USE_SKINNING
	vec4 skinVertex = bindMatrix * vec4( transformed, 1.0 );
	vec4 skinned = vec4( 0.0 );
	skinned += boneMatX * skinVertex * skinWeight.x;
	skinned += boneMatY * skinVertex * skinWeight.y;
	skinned += boneMatZ * skinVertex * skinWeight.z;
	skinned += boneMatW * skinVertex * skinWeight.w;
	transformed = ( bindMatrixInverse * skinned ).xyz;
#endif`,RS=`#ifdef USE_SKINNING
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
#endif`,PS=`float specularStrength;
#ifdef USE_SPECULARMAP
	vec4 texelSpecular = texture2D( specularMap, vSpecularMapUv );
	specularStrength = texelSpecular.r;
#else
	specularStrength = 1.0;
#endif`,IS=`#ifdef USE_SPECULARMAP
	uniform sampler2D specularMap;
#endif`,DS=`#if defined( TONE_MAPPING )
	gl_FragColor.rgb = toneMapping( gl_FragColor.rgb );
#endif`,FS=`#ifndef saturate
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
vec3 CustomToneMapping( vec3 color ) { return color; }`,LS=`#ifdef USE_TRANSMISSION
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
#endif`,US=`#ifdef USE_TRANSMISSION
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
#endif`,NS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,OS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,kS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,BS=`#if defined( USE_ENVMAP ) || defined( DISTANCE ) || defined ( USE_SHADOWMAP ) || defined ( USE_TRANSMISSION ) || NUM_SPOT_LIGHT_COORDS > 0
	vec4 worldPosition = vec4( transformed, 1.0 );
	#ifdef USE_BATCHING
		worldPosition = batchingMatrix * worldPosition;
	#endif
	#ifdef USE_INSTANCING
		worldPosition = instanceMatrix * worldPosition;
	#endif
	worldPosition = modelMatrix * worldPosition;
#endif`,zS=`varying vec2 vUv;
uniform mat3 uvTransform;
void main() {
	vUv = ( uvTransform * vec3( uv, 1 ) ).xy;
	gl_Position = vec4( position.xy, 1.0, 1.0 );
}`,VS=`uniform sampler2D t2D;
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
}`,HS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,GS=`#ifdef ENVMAP_TYPE_CUBE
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
}`,WS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,XS=`uniform samplerCube tCube;
uniform float tFlip;
uniform float opacity;
varying vec3 vWorldDirection;
void main() {
	vec4 texColor = textureCube( tCube, vec3( tFlip * vWorldDirection.x, vWorldDirection.yz ) );
	gl_FragColor = texColor;
	gl_FragColor.a *= opacity;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,qS=`#include <common>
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
}`,$S=`#if DEPTH_PACKING == 3200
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
}`,YS=`#define DISTANCE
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
}`,jS=`#define DISTANCE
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
}`,ZS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
}`,JS=`uniform sampler2D tEquirect;
varying vec3 vWorldDirection;
#include <common>
void main() {
	vec3 direction = normalize( vWorldDirection );
	vec2 sampleUV = equirectUv( direction );
	gl_FragColor = texture2D( tEquirect, sampleUV );
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,KS=`uniform float scale;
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
}`,QS=`uniform vec3 diffuse;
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
}`,tM=`#include <common>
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
}`,eM=`uniform vec3 diffuse;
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
}`,nM=`#define LAMBERT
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
}`,iM=`#define LAMBERT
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
}`,rM=`#define MATCAP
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
}`,sM=`#define MATCAP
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
}`,oM=`#define NORMAL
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
}`,aM=`#define NORMAL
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
}`,cM=`#define PHONG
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
}`,lM=`#define PHONG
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
}`,hM=`#define STANDARD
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
}`,uM=`#define STANDARD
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
}`,fM=`#define TOON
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
}`,dM=`#define TOON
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
}`,pM=`uniform float size;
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
}`,mM=`uniform vec3 diffuse;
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
}`,gM=`#include <common>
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
}`,_M=`uniform vec3 color;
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
}`,vM=`uniform float rotation;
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
}`,yM=`uniform vec3 diffuse;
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
}`,_e={alphahash_fragment:V1,alphahash_pars_fragment:H1,alphamap_fragment:G1,alphamap_pars_fragment:W1,alphatest_fragment:X1,alphatest_pars_fragment:q1,aomap_fragment:$1,aomap_pars_fragment:Y1,batching_pars_vertex:j1,batching_vertex:Z1,begin_vertex:J1,beginnormal_vertex:K1,bsdfs:Q1,iridescence_fragment:tb,bumpmap_pars_fragment:eb,clipping_planes_fragment:nb,clipping_planes_pars_fragment:ib,clipping_planes_pars_vertex:rb,clipping_planes_vertex:sb,color_fragment:ob,color_pars_fragment:ab,color_pars_vertex:cb,color_vertex:lb,common:hb,cube_uv_reflection_fragment:ub,defaultnormal_vertex:fb,displacementmap_pars_vertex:db,displacementmap_vertex:pb,emissivemap_fragment:mb,emissivemap_pars_fragment:gb,colorspace_fragment:_b,colorspace_pars_fragment:vb,envmap_fragment:yb,envmap_common_pars_fragment:xb,envmap_pars_fragment:bb,envmap_pars_vertex:Sb,envmap_physical_pars_fragment:Fb,envmap_vertex:Mb,fog_vertex:wb,fog_pars_vertex:Eb,fog_fragment:Tb,fog_pars_fragment:Ab,gradientmap_pars_fragment:Cb,lightmap_pars_fragment:Rb,lights_lambert_fragment:Pb,lights_lambert_pars_fragment:Ib,lights_pars_begin:Db,lights_toon_fragment:Lb,lights_toon_pars_fragment:Ub,lights_phong_fragment:Nb,lights_phong_pars_fragment:Ob,lights_physical_fragment:kb,lights_physical_pars_fragment:Bb,lights_fragment_begin:zb,lights_fragment_maps:Vb,lights_fragment_end:Hb,logdepthbuf_fragment:Gb,logdepthbuf_pars_fragment:Wb,logdepthbuf_pars_vertex:Xb,logdepthbuf_vertex:qb,map_fragment:$b,map_pars_fragment:Yb,map_particle_fragment:jb,map_particle_pars_fragment:Zb,metalnessmap_fragment:Jb,metalnessmap_pars_fragment:Kb,morphinstance_vertex:Qb,morphcolor_vertex:tS,morphnormal_vertex:eS,morphtarget_pars_vertex:nS,morphtarget_vertex:iS,normal_fragment_begin:rS,normal_fragment_maps:sS,normal_pars_fragment:oS,normal_pars_vertex:aS,normal_vertex:cS,normalmap_pars_fragment:lS,clearcoat_normal_fragment_begin:hS,clearcoat_normal_fragment_maps:uS,clearcoat_pars_fragment:fS,iridescence_pars_fragment:dS,opaque_fragment:pS,packing:mS,premultiplied_alpha_fragment:gS,project_vertex:_S,dithering_fragment:vS,dithering_pars_fragment:yS,roughnessmap_fragment:xS,roughnessmap_pars_fragment:bS,shadowmap_pars_fragment:SS,shadowmap_pars_vertex:MS,shadowmap_vertex:wS,shadowmask_pars_fragment:ES,skinbase_vertex:TS,skinning_pars_vertex:AS,skinning_vertex:CS,skinnormal_vertex:RS,specularmap_fragment:PS,specularmap_pars_fragment:IS,tonemapping_fragment:DS,tonemapping_pars_fragment:FS,transmission_fragment:LS,transmission_pars_fragment:US,uv_pars_fragment:NS,uv_pars_vertex:OS,uv_vertex:kS,worldpos_vertex:BS,background_vert:zS,background_frag:VS,backgroundCube_vert:HS,backgroundCube_frag:GS,cube_vert:WS,cube_frag:XS,depth_vert:qS,depth_frag:$S,distanceRGBA_vert:YS,distanceRGBA_frag:jS,equirect_vert:ZS,equirect_frag:JS,linedashed_vert:KS,linedashed_frag:QS,meshbasic_vert:tM,meshbasic_frag:eM,meshlambert_vert:nM,meshlambert_frag:iM,meshmatcap_vert:rM,meshmatcap_frag:sM,meshnormal_vert:oM,meshnormal_frag:aM,meshphong_vert:cM,meshphong_frag:lM,meshphysical_vert:hM,meshphysical_frag:uM,meshtoon_vert:fM,meshtoon_frag:dM,points_vert:pM,points_frag:mM,shadow_vert:gM,shadow_frag:_M,sprite_vert:vM,sprite_frag:yM},kt={common:{diffuse:{value:new $t(16777215)},opacity:{value:1},map:{value:null},mapTransform:{value:new me},alphaMap:{value:null},alphaMapTransform:{value:new me},alphaTest:{value:0}},specularmap:{specularMap:{value:null},specularMapTransform:{value:new me}},envmap:{envMap:{value:null},envMapRotation:{value:new me},flipEnvMap:{value:-1},reflectivity:{value:1},ior:{value:1.5},refractionRatio:{value:.98}},aomap:{aoMap:{value:null},aoMapIntensity:{value:1},aoMapTransform:{value:new me}},lightmap:{lightMap:{value:null},lightMapIntensity:{value:1},lightMapTransform:{value:new me}},bumpmap:{bumpMap:{value:null},bumpMapTransform:{value:new me},bumpScale:{value:1}},normalmap:{normalMap:{value:null},normalMapTransform:{value:new me},normalScale:{value:new ge(1,1)}},displacementmap:{displacementMap:{value:null},displacementMapTransform:{value:new me},displacementScale:{value:1},displacementBias:{value:0}},emissivemap:{emissiveMap:{value:null},emissiveMapTransform:{value:new me}},metalnessmap:{metalnessMap:{value:null},metalnessMapTransform:{value:new me}},roughnessmap:{roughnessMap:{value:null},roughnessMapTransform:{value:new me}},gradientmap:{gradientMap:{value:null}},fog:{fogDensity:{value:25e-5},fogNear:{value:1},fogFar:{value:2e3},fogColor:{value:new $t(16777215)}},lights:{ambientLightColor:{value:[]},lightProbe:{value:[]},directionalLights:{value:[],properties:{direction:{},color:{}}},directionalLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},directionalShadowMap:{value:[]},directionalShadowMatrix:{value:[]},spotLights:{value:[],properties:{color:{},position:{},direction:{},distance:{},coneCos:{},penumbraCos:{},decay:{}}},spotLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},spotLightMap:{value:[]},spotShadowMap:{value:[]},spotLightMatrix:{value:[]},pointLights:{value:[],properties:{color:{},position:{},decay:{},distance:{}}},pointLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{},shadowCameraNear:{},shadowCameraFar:{}}},pointShadowMap:{value:[]},pointShadowMatrix:{value:[]},hemisphereLights:{value:[],properties:{direction:{},skyColor:{},groundColor:{}}},rectAreaLights:{value:[],properties:{color:{},position:{},width:{},height:{}}},ltc_1:{value:null},ltc_2:{value:null}},points:{diffuse:{value:new $t(16777215)},opacity:{value:1},size:{value:1},scale:{value:1},map:{value:null},alphaMap:{value:null},alphaMapTransform:{value:new me},alphaTest:{value:0},uvTransform:{value:new me}},sprite:{diffuse:{value:new $t(16777215)},opacity:{value:1},center:{value:new ge(.5,.5)},rotation:{value:0},map:{value:null},mapTransform:{value:new me},alphaMap:{value:null},alphaMapTransform:{value:new me},alphaTest:{value:0}}},Yi={basic:{uniforms:bn([kt.common,kt.specularmap,kt.envmap,kt.aomap,kt.lightmap,kt.fog]),vertexShader:_e.meshbasic_vert,fragmentShader:_e.meshbasic_frag},lambert:{uniforms:bn([kt.common,kt.specularmap,kt.envmap,kt.aomap,kt.lightmap,kt.emissivemap,kt.bumpmap,kt.normalmap,kt.displacementmap,kt.fog,kt.lights,{emissive:{value:new $t(0)}}]),vertexShader:_e.meshlambert_vert,fragmentShader:_e.meshlambert_frag},phong:{uniforms:bn([kt.common,kt.specularmap,kt.envmap,kt.aomap,kt.lightmap,kt.emissivemap,kt.bumpmap,kt.normalmap,kt.displacementmap,kt.fog,kt.lights,{emissive:{value:new $t(0)},specular:{value:new $t(1118481)},shininess:{value:30}}]),vertexShader:_e.meshphong_vert,fragmentShader:_e.meshphong_frag},standard:{uniforms:bn([kt.common,kt.envmap,kt.aomap,kt.lightmap,kt.emissivemap,kt.bumpmap,kt.normalmap,kt.displacementmap,kt.roughnessmap,kt.metalnessmap,kt.fog,kt.lights,{emissive:{value:new $t(0)},roughness:{value:1},metalness:{value:0},envMapIntensity:{value:1}}]),vertexShader:_e.meshphysical_vert,fragmentShader:_e.meshphysical_frag},toon:{uniforms:bn([kt.common,kt.aomap,kt.lightmap,kt.emissivemap,kt.bumpmap,kt.normalmap,kt.displacementmap,kt.gradientmap,kt.fog,kt.lights,{emissive:{value:new $t(0)}}]),vertexShader:_e.meshtoon_vert,fragmentShader:_e.meshtoon_frag},matcap:{uniforms:bn([kt.common,kt.bumpmap,kt.normalmap,kt.displacementmap,kt.fog,{matcap:{value:null}}]),vertexShader:_e.meshmatcap_vert,fragmentShader:_e.meshmatcap_frag},points:{uniforms:bn([kt.points,kt.fog]),vertexShader:_e.points_vert,fragmentShader:_e.points_frag},dashed:{uniforms:bn([kt.common,kt.fog,{scale:{value:1},dashSize:{value:1},totalSize:{value:2}}]),vertexShader:_e.linedashed_vert,fragmentShader:_e.linedashed_frag},depth:{uniforms:bn([kt.common,kt.displacementmap]),vertexShader:_e.depth_vert,fragmentShader:_e.depth_frag},normal:{uniforms:bn([kt.common,kt.bumpmap,kt.normalmap,kt.displacementmap,{opacity:{value:1}}]),vertexShader:_e.meshnormal_vert,fragmentShader:_e.meshnormal_frag},sprite:{uniforms:bn([kt.sprite,kt.fog]),vertexShader:_e.sprite_vert,fragmentShader:_e.sprite_frag},background:{uniforms:{uvTransform:{value:new me},t2D:{value:null},backgroundIntensity:{value:1}},vertexShader:_e.background_vert,fragmentShader:_e.background_frag},backgroundCube:{uniforms:{envMap:{value:null},flipEnvMap:{value:-1},backgroundBlurriness:{value:0},backgroundIntensity:{value:1},backgroundRotation:{value:new me}},vertexShader:_e.backgroundCube_vert,fragmentShader:_e.backgroundCube_frag},cube:{uniforms:{tCube:{value:null},tFlip:{value:-1},opacity:{value:1}},vertexShader:_e.cube_vert,fragmentShader:_e.cube_frag},equirect:{uniforms:{tEquirect:{value:null}},vertexShader:_e.equirect_vert,fragmentShader:_e.equirect_frag},distanceRGBA:{uniforms:bn([kt.common,kt.displacementmap,{referencePosition:{value:new K},nearDistance:{value:1},farDistance:{value:1e3}}]),vertexShader:_e.distanceRGBA_vert,fragmentShader:_e.distanceRGBA_frag},shadow:{uniforms:bn([kt.lights,kt.fog,{color:{value:new $t(0)},opacity:{value:1}}]),vertexShader:_e.shadow_vert,fragmentShader:_e.shadow_frag}};Yi.physical={uniforms:bn([Yi.standard.uniforms,{clearcoat:{value:0},clearcoatMap:{value:null},clearcoatMapTransform:{value:new me},clearcoatNormalMap:{value:null},clearcoatNormalMapTransform:{value:new me},clearcoatNormalScale:{value:new ge(1,1)},clearcoatRoughness:{value:0},clearcoatRoughnessMap:{value:null},clearcoatRoughnessMapTransform:{value:new me},dispersion:{value:0},iridescence:{value:0},iridescenceMap:{value:null},iridescenceMapTransform:{value:new me},iridescenceIOR:{value:1.3},iridescenceThicknessMinimum:{value:100},iridescenceThicknessMaximum:{value:400},iridescenceThicknessMap:{value:null},iridescenceThicknessMapTransform:{value:new me},sheen:{value:0},sheenColor:{value:new $t(0)},sheenColorMap:{value:null},sheenColorMapTransform:{value:new me},sheenRoughness:{value:1},sheenRoughnessMap:{value:null},sheenRoughnessMapTransform:{value:new me},transmission:{value:0},transmissionMap:{value:null},transmissionMapTransform:{value:new me},transmissionSamplerSize:{value:new ge},transmissionSamplerMap:{value:null},thickness:{value:0},thicknessMap:{value:null},thicknessMapTransform:{value:new me},attenuationDistance:{value:0},attenuationColor:{value:new $t(0)},specularColor:{value:new $t(1,1,1)},specularColorMap:{value:null},specularColorMapTransform:{value:new me},specularIntensity:{value:1},specularIntensityMap:{value:null},specularIntensityMapTransform:{value:new me},anisotropyVector:{value:new ge},anisotropyMap:{value:null},anisotropyMapTransform:{value:new me}}]),vertexShader:_e.meshphysical_vert,fragmentShader:_e.meshphysical_frag};var sh={r:0,b:0,g:0},ps=new Cn,xM=new Le;function bM(i,t,e,n,r,s,a){let l=new $t(0),u=s===!0?0:1,h,d,f=null,m=0,g=null;function x(w){let S=w.isScene===!0?w.background:null;return S&&S.isTexture&&(S=(w.backgroundBlurriness>0?e:t).get(S)),S}function b(w){let S=!1,A=x(w);A===null?_(l,u):A&&A.isColor&&(_(A,1),S=!0);let R=i.xr.getEnvironmentBlendMode();R==="additive"?n.buffers.color.setClear(0,0,0,1,a):R==="alpha-blend"&&n.buffers.color.setClear(0,0,0,0,a),(i.autoClear||S)&&(n.buffers.depth.setTest(!0),n.buffers.depth.setMask(!0),n.buffers.color.setMask(!0),i.clear(i.autoClearColor,i.autoClearDepth,i.autoClearStencil))}function y(w,S){let A=x(S);A&&(A.isCubeTexture||A.mapping===va)?(d===void 0&&(d=new Ie(new Ar(1,1,1),new Ei({name:"BackgroundCubeMaterial",uniforms:ds(Yi.backgroundCube.uniforms),vertexShader:Yi.backgroundCube.vertexShader,fragmentShader:Yi.backgroundCube.fragmentShader,side:fn,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),d.geometry.deleteAttribute("normal"),d.geometry.deleteAttribute("uv"),d.onBeforeRender=function(R,N,I){this.matrixWorld.copyPosition(I.matrixWorld)},Object.defineProperty(d.material,"envMap",{get:function(){return this.uniforms.envMap.value}}),r.update(d)),ps.copy(S.backgroundRotation),ps.x*=-1,ps.y*=-1,ps.z*=-1,A.isCubeTexture&&A.isRenderTargetTexture===!1&&(ps.y*=-1,ps.z*=-1),d.material.uniforms.envMap.value=A,d.material.uniforms.flipEnvMap.value=A.isCubeTexture&&A.isRenderTargetTexture===!1?-1:1,d.material.uniforms.backgroundBlurriness.value=S.backgroundBlurriness,d.material.uniforms.backgroundIntensity.value=S.backgroundIntensity,d.material.uniforms.backgroundRotation.value.setFromMatrix4(xM.makeRotationFromEuler(ps)),d.material.toneMapped=Te.getTransfer(A.colorSpace)!==Fe,(f!==A||m!==A.version||g!==i.toneMapping)&&(d.material.needsUpdate=!0,f=A,m=A.version,g=i.toneMapping),d.layers.enableAll(),w.unshift(d,d.geometry,d.material,0,0,null)):A&&A.isTexture&&(h===void 0&&(h=new Ie(new Ti(2,2),new Ei({name:"BackgroundMaterial",uniforms:ds(Yi.background.uniforms),vertexShader:Yi.background.vertexShader,fragmentShader:Yi.background.fragmentShader,side:Mi,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),h.geometry.deleteAttribute("normal"),Object.defineProperty(h.material,"map",{get:function(){return this.uniforms.t2D.value}}),r.update(h)),h.material.uniforms.t2D.value=A,h.material.uniforms.backgroundIntensity.value=S.backgroundIntensity,h.material.toneMapped=Te.getTransfer(A.colorSpace)!==Fe,A.matrixAutoUpdate===!0&&A.updateMatrix(),h.material.uniforms.uvTransform.value.copy(A.matrix),(f!==A||m!==A.version||g!==i.toneMapping)&&(h.material.needsUpdate=!0,f=A,m=A.version,g=i.toneMapping),h.layers.enableAll(),w.unshift(h,h.geometry,h.material,0,0,null))}function _(w,S){w.getRGB(sh,mf(i)),n.buffers.color.setClear(sh.r,sh.g,sh.b,S,a)}function E(){d!==void 0&&(d.geometry.dispose(),d.material.dispose(),d=void 0),h!==void 0&&(h.geometry.dispose(),h.material.dispose(),h=void 0)}return{getClearColor:function(){return l},setClearColor:function(w,S=1){l.set(w),u=S,_(l,u)},getClearAlpha:function(){return u},setClearAlpha:function(w){u=w,_(l,u)},render:b,addToRenderList:y,dispose:E}}function SM(i,t){let e=i.getParameter(i.MAX_VERTEX_ATTRIBS),n={},r=m(null),s=r,a=!1;function l(C,z,L,X,B){let q=!1,W=f(X,L,z);s!==W&&(s=W,h(s.object)),q=g(C,X,L,B),q&&x(C,X,L,B),B!==null&&t.update(B,i.ELEMENT_ARRAY_BUFFER),(q||a)&&(a=!1,S(C,z,L,X),B!==null&&i.bindBuffer(i.ELEMENT_ARRAY_BUFFER,t.get(B).buffer))}function u(){return i.createVertexArray()}function h(C){return i.bindVertexArray(C)}function d(C){return i.deleteVertexArray(C)}function f(C,z,L){let X=L.wireframe===!0,B=n[C.id];B===void 0&&(B={},n[C.id]=B);let q=B[z.id];q===void 0&&(q={},B[z.id]=q);let W=q[X];return W===void 0&&(W=m(u()),q[X]=W),W}function m(C){let z=[],L=[],X=[];for(let B=0;B<e;B++)z[B]=0,L[B]=0,X[B]=0;return{geometry:null,program:null,wireframe:!1,newAttributes:z,enabledAttributes:L,attributeDivisors:X,object:C,attributes:{},index:null}}function g(C,z,L,X){let B=s.attributes,q=z.attributes,W=0,$=L.getAttributes();for(let G in $)if($[G].location>=0){let nt=B[G],_t=q[G];if(_t===void 0&&(G==="instanceMatrix"&&C.instanceMatrix&&(_t=C.instanceMatrix),G==="instanceColor"&&C.instanceColor&&(_t=C.instanceColor)),nt===void 0||nt.attribute!==_t||_t&&nt.data!==_t.data)return!0;W++}return s.attributesNum!==W||s.index!==X}function x(C,z,L,X){let B={},q=z.attributes,W=0,$=L.getAttributes();for(let G in $)if($[G].location>=0){let nt=q[G];nt===void 0&&(G==="instanceMatrix"&&C.instanceMatrix&&(nt=C.instanceMatrix),G==="instanceColor"&&C.instanceColor&&(nt=C.instanceColor));let _t={};_t.attribute=nt,nt&&nt.data&&(_t.data=nt.data),B[G]=_t,W++}s.attributes=B,s.attributesNum=W,s.index=X}function b(){let C=s.newAttributes;for(let z=0,L=C.length;z<L;z++)C[z]=0}function y(C){_(C,0)}function _(C,z){let L=s.newAttributes,X=s.enabledAttributes,B=s.attributeDivisors;L[C]=1,X[C]===0&&(i.enableVertexAttribArray(C),X[C]=1),B[C]!==z&&(i.vertexAttribDivisor(C,z),B[C]=z)}function E(){let C=s.newAttributes,z=s.enabledAttributes;for(let L=0,X=z.length;L<X;L++)z[L]!==C[L]&&(i.disableVertexAttribArray(L),z[L]=0)}function w(C,z,L,X,B,q,W){W===!0?i.vertexAttribIPointer(C,z,L,B,q):i.vertexAttribPointer(C,z,L,X,B,q)}function S(C,z,L,X){b();let B=X.attributes,q=L.getAttributes(),W=z.defaultAttributeValues;for(let $ in q){let G=q[$];if(G.location>=0){let j=B[$];if(j===void 0&&($==="instanceMatrix"&&C.instanceMatrix&&(j=C.instanceMatrix),$==="instanceColor"&&C.instanceColor&&(j=C.instanceColor)),j!==void 0){let nt=j.normalized,_t=j.itemSize,Ft=t.get(j);if(Ft===void 0)continue;let Ht=Ft.buffer,Kt=Ft.type,ee=Ft.bytesPerElement,at=Kt===i.INT||Kt===i.UNSIGNED_INT||j.gpuType===Ml;if(j.isInterleavedBufferAttribute){let ot=j.data,xt=ot.stride,It=j.offset;if(ot.isInstancedInterleavedBuffer){for(let At=0;At<G.locationSize;At++)_(G.location+At,ot.meshPerAttribute);C.isInstancedMesh!==!0&&X._maxInstanceCount===void 0&&(X._maxInstanceCount=ot.meshPerAttribute*ot.count)}else for(let At=0;At<G.locationSize;At++)y(G.location+At);i.bindBuffer(i.ARRAY_BUFFER,Ht);for(let At=0;At<G.locationSize;At++)w(G.location+At,_t/G.locationSize,Kt,nt,xt*ee,(It+_t/G.locationSize*At)*ee,at)}else{if(j.isInstancedBufferAttribute){for(let ot=0;ot<G.locationSize;ot++)_(G.location+ot,j.meshPerAttribute);C.isInstancedMesh!==!0&&X._maxInstanceCount===void 0&&(X._maxInstanceCount=j.meshPerAttribute*j.count)}else for(let ot=0;ot<G.locationSize;ot++)y(G.location+ot);i.bindBuffer(i.ARRAY_BUFFER,Ht);for(let ot=0;ot<G.locationSize;ot++)w(G.location+ot,_t/G.locationSize,Kt,nt,_t*ee,_t/G.locationSize*ot*ee,at)}}else if(W!==void 0){let nt=W[$];if(nt!==void 0)switch(nt.length){case 2:i.vertexAttrib2fv(G.location,nt);break;case 3:i.vertexAttrib3fv(G.location,nt);break;case 4:i.vertexAttrib4fv(G.location,nt);break;default:i.vertexAttrib1fv(G.location,nt)}}}}E()}function A(){I();for(let C in n){let z=n[C];for(let L in z){let X=z[L];for(let B in X)d(X[B].object),delete X[B];delete z[L]}delete n[C]}}function R(C){if(n[C.id]===void 0)return;let z=n[C.id];for(let L in z){let X=z[L];for(let B in X)d(X[B].object),delete X[B];delete z[L]}delete n[C.id]}function N(C){for(let z in n){let L=n[z];if(L[C.id]===void 0)continue;let X=L[C.id];for(let B in X)d(X[B].object),delete X[B];delete L[C.id]}}function I(){P(),a=!0,s!==r&&(s=r,h(s.object))}function P(){r.geometry=null,r.program=null,r.wireframe=!1}return{setup:l,reset:I,resetDefaultState:P,dispose:A,releaseStatesOfGeometry:R,releaseStatesOfProgram:N,initAttributes:b,enableAttribute:y,disableUnusedAttributes:E}}function MM(i,t,e){let n;function r(h){n=h}function s(h,d){i.drawArrays(n,h,d),e.update(d,n,1)}function a(h,d,f){f!==0&&(i.drawArraysInstanced(n,h,d,f),e.update(d,n,f))}function l(h,d,f){if(f===0)return;t.get("WEBGL_multi_draw").multiDrawArraysWEBGL(n,h,0,d,0,f);let g=0;for(let x=0;x<f;x++)g+=d[x];e.update(g,n,1)}function u(h,d,f,m){if(f===0)return;let g=t.get("WEBGL_multi_draw");if(g===null)for(let x=0;x<h.length;x++)a(h[x],d[x],m[x]);else{g.multiDrawArraysInstancedWEBGL(n,h,0,d,0,m,0,f);let x=0;for(let b=0;b<f;b++)x+=d[b]*m[b];e.update(x,n,1)}}this.setMode=r,this.render=s,this.renderInstances=a,this.renderMultiDraw=l,this.renderMultiDrawInstances=u}function wM(i,t,e,n){let r;function s(){if(r!==void 0)return r;if(t.has("EXT_texture_filter_anisotropic")===!0){let N=t.get("EXT_texture_filter_anisotropic");r=i.getParameter(N.MAX_TEXTURE_MAX_ANISOTROPY_EXT)}else r=0;return r}function a(N){return!(N!==xn&&n.convert(N)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_FORMAT))}function l(N){let I=N===io&&(t.has("EXT_color_buffer_half_float")||t.has("EXT_color_buffer_float"));return!(N!==Ai&&n.convert(N)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_TYPE)&&N!==Ci&&!I)}function u(N){if(N==="highp"){if(i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.HIGH_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.HIGH_FLOAT).precision>0)return"highp";N="mediump"}return N==="mediump"&&i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.MEDIUM_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.MEDIUM_FLOAT).precision>0?"mediump":"lowp"}let h=e.precision!==void 0?e.precision:"highp",d=u(h);d!==h&&(console.warn("THREE.WebGLRenderer:",h,"not supported, using",d,"instead."),h=d);let f=e.logarithmicDepthBuffer===!0,m=e.reversedDepthBuffer===!0&&t.has("EXT_clip_control"),g=i.getParameter(i.MAX_TEXTURE_IMAGE_UNITS),x=i.getParameter(i.MAX_VERTEX_TEXTURE_IMAGE_UNITS),b=i.getParameter(i.MAX_TEXTURE_SIZE),y=i.getParameter(i.MAX_CUBE_MAP_TEXTURE_SIZE),_=i.getParameter(i.MAX_VERTEX_ATTRIBS),E=i.getParameter(i.MAX_VERTEX_UNIFORM_VECTORS),w=i.getParameter(i.MAX_VARYING_VECTORS),S=i.getParameter(i.MAX_FRAGMENT_UNIFORM_VECTORS),A=x>0,R=i.getParameter(i.MAX_SAMPLES);return{isWebGL2:!0,getMaxAnisotropy:s,getMaxPrecision:u,textureFormatReadable:a,textureTypeReadable:l,precision:h,logarithmicDepthBuffer:f,reversedDepthBuffer:m,maxTextures:g,maxVertexTextures:x,maxTextureSize:b,maxCubemapSize:y,maxAttributes:_,maxVertexUniforms:E,maxVaryings:w,maxFragmentUniforms:S,vertexTextures:A,maxSamples:R}}function EM(i){let t=this,e=null,n=0,r=!1,s=!1,a=new Gi,l=new me,u={value:null,needsUpdate:!1};this.uniform=u,this.numPlanes=0,this.numIntersection=0,this.init=function(f,m){let g=f.length!==0||m||n!==0||r;return r=m,n=f.length,g},this.beginShadows=function(){s=!0,d(null)},this.endShadows=function(){s=!1},this.setGlobalState=function(f,m){e=d(f,m,0)},this.setState=function(f,m,g){let x=f.clippingPlanes,b=f.clipIntersection,y=f.clipShadows,_=i.get(f);if(!r||x===null||x.length===0||s&&!y)s?d(null):h();else{let E=s?0:n,w=E*4,S=_.clippingState||null;u.value=S,S=d(x,m,w,g);for(let A=0;A!==w;++A)S[A]=e[A];_.clippingState=S,this.numIntersection=b?this.numPlanes:0,this.numPlanes+=E}};function h(){u.value!==e&&(u.value=e,u.needsUpdate=n>0),t.numPlanes=n,t.numIntersection=0}function d(f,m,g,x){let b=f!==null?f.length:0,y=null;if(b!==0){if(y=u.value,x!==!0||y===null){let _=g+b*4,E=m.matrixWorldInverse;l.getNormalMatrix(E),(y===null||y.length<_)&&(y=new Float32Array(_));for(let w=0,S=g;w!==b;++w,S+=4)a.copy(f[w]).applyMatrix4(E,l),a.normal.toArray(y,S),y[S+3]=a.constant}u.value=y,u.needsUpdate=!0}return t.numPlanes=b,t.numIntersection=0,y}}function TM(i){let t=new WeakMap;function e(a,l){return l===xl?a.mapping=us:l===bl&&(a.mapping=fs),a}function n(a){if(a&&a.isTexture){let l=a.mapping;if(l===xl||l===bl)if(t.has(a)){let u=t.get(a).texture;return e(u,a.mapping)}else{let u=a.image;if(u&&u.height>0){let h=new Jc(u.height);return h.fromEquirectangularTexture(i,a),t.set(a,h),a.addEventListener("dispose",r),e(h.texture,a.mapping)}else return null}}return a}function r(a){let l=a.target;l.removeEventListener("dispose",r);let u=t.get(l);u!==void 0&&(t.delete(l),u.dispose())}function s(){t=new WeakMap}return{get:n,dispose:s}}var ao=4,Xm=[.125,.215,.35,.446,.526,.582],_s=20,yf=new ga,qm=new $t,xf=null,bf=0,Sf=0,Mf=!1,gs=(1+Math.sqrt(5))/2,oo=1/gs,$m=[new K(-gs,oo,0),new K(gs,oo,0),new K(-oo,0,gs),new K(oo,0,gs),new K(0,gs,-oo),new K(0,gs,oo),new K(-1,1,-1),new K(1,1,-1),new K(-1,1,1),new K(1,1,1)],AM=new K,ch=class{constructor(t){this._renderer=t,this._pingPongRenderTarget=null,this._lodMax=0,this._cubeSize=0,this._lodPlanes=[],this._sizeLods=[],this._sigmas=[],this._blurMaterial=null,this._cubemapMaterial=null,this._equirectMaterial=null,this._compileMaterial(this._blurMaterial)}fromScene(t,e=0,n=.1,r=100,s={}){let{size:a=256,position:l=AM}=s;xf=this._renderer.getRenderTarget(),bf=this._renderer.getActiveCubeFace(),Sf=this._renderer.getActiveMipmapLevel(),Mf=this._renderer.xr.enabled,this._renderer.xr.enabled=!1,this._setSize(a);let u=this._allocateTargets();return u.depthBuffer=!0,this._sceneToCubeUV(t,n,r,u,l),e>0&&this._blur(u,0,0,e),this._applyPMREM(u),this._cleanup(u),u}fromEquirectangular(t,e=null){return this._fromTexture(t,e)}fromCubemap(t,e=null){return this._fromTexture(t,e)}compileCubemapShader(){this._cubemapMaterial===null&&(this._cubemapMaterial=Zm(),this._compileMaterial(this._cubemapMaterial))}compileEquirectangularShader(){this._equirectMaterial===null&&(this._equirectMaterial=jm(),this._compileMaterial(this._equirectMaterial))}dispose(){this._dispose(),this._cubemapMaterial!==null&&this._cubemapMaterial.dispose(),this._equirectMaterial!==null&&this._equirectMaterial.dispose()}_setSize(t){this._lodMax=Math.floor(Math.log2(t)),this._cubeSize=Math.pow(2,this._lodMax)}_dispose(){this._blurMaterial!==null&&this._blurMaterial.dispose(),this._pingPongRenderTarget!==null&&this._pingPongRenderTarget.dispose();for(let t=0;t<this._lodPlanes.length;t++)this._lodPlanes[t].dispose()}_cleanup(t){this._renderer.setRenderTarget(xf,bf,Sf),this._renderer.xr.enabled=Mf,t.scissorTest=!1,oh(t,0,0,t.width,t.height)}_fromTexture(t,e){t.mapping===us||t.mapping===fs?this._setSize(t.image.length===0?16:t.image[0].width||t.image[0].image.width):this._setSize(t.image.width/4),xf=this._renderer.getRenderTarget(),bf=this._renderer.getActiveCubeFace(),Sf=this._renderer.getActiveMipmapLevel(),Mf=this._renderer.xr.enabled,this._renderer.xr.enabled=!1;let n=e||this._allocateTargets();return this._textureToCubeUV(t,n),this._applyPMREM(n),this._cleanup(n),n}_allocateTargets(){let t=3*Math.max(this._cubeSize,112),e=4*this._cubeSize,n={magFilter:Tn,minFilter:Tn,generateMipmaps:!1,type:io,format:xn,colorSpace:cs,depthBuffer:!1},r=Ym(t,e,n);if(this._pingPongRenderTarget===null||this._pingPongRenderTarget.width!==t||this._pingPongRenderTarget.height!==e){this._pingPongRenderTarget!==null&&this._dispose(),this._pingPongRenderTarget=Ym(t,e,n);let{_lodMax:s}=this;({sizeLods:this._sizeLods,lodPlanes:this._lodPlanes,sigmas:this._sigmas}=CM(s)),this._blurMaterial=RM(s,t,e)}return r}_compileMaterial(t){let e=new Ie(this._lodPlanes[0],t);this._renderer.compile(e,yf)}_sceneToCubeUV(t,e,n,r,s){let u=new En(90,1,e,n),h=[1,-1,1,1,1,1],d=[1,1,1,-1,-1,-1],f=this._renderer,m=f.autoClear,g=f.toneMapping;f.getClearColor(qm),f.toneMapping=hr,f.autoClear=!1,f.state.buffers.depth.getReversed()&&(f.setRenderTarget(r),f.clearDepth(),f.setRenderTarget(null));let b=new wi({name:"PMREM.Background",side:fn,depthWrite:!1,depthTest:!1}),y=new Ie(new Ar,b),_=!1,E=t.background;E?E.isColor&&(b.color.copy(E),t.background=null,_=!0):(b.color.copy(qm),_=!0);for(let w=0;w<6;w++){let S=w%3;S===0?(u.up.set(0,h[w],0),u.position.set(s.x,s.y,s.z),u.lookAt(s.x+d[w],s.y,s.z)):S===1?(u.up.set(0,0,h[w]),u.position.set(s.x,s.y,s.z),u.lookAt(s.x,s.y+d[w],s.z)):(u.up.set(0,h[w],0),u.position.set(s.x,s.y,s.z),u.lookAt(s.x,s.y,s.z+d[w]));let A=this._cubeSize;oh(r,S*A,w>2?A:0,A,A),f.setRenderTarget(r),_&&f.render(y,u),f.render(t,u)}y.geometry.dispose(),y.material.dispose(),f.toneMapping=g,f.autoClear=m,t.background=E}_textureToCubeUV(t,e){let n=this._renderer,r=t.mapping===us||t.mapping===fs;r?(this._cubemapMaterial===null&&(this._cubemapMaterial=Zm()),this._cubemapMaterial.uniforms.flipEnvMap.value=t.isRenderTargetTexture===!1?-1:1):this._equirectMaterial===null&&(this._equirectMaterial=jm());let s=r?this._cubemapMaterial:this._equirectMaterial,a=new Ie(this._lodPlanes[0],s),l=s.uniforms;l.envMap.value=t;let u=this._cubeSize;oh(e,0,0,3*u,2*u),n.setRenderTarget(e),n.render(a,yf)}_applyPMREM(t){let e=this._renderer,n=e.autoClear;e.autoClear=!1;let r=this._lodPlanes.length;for(let s=1;s<r;s++){let a=Math.sqrt(this._sigmas[s]*this._sigmas[s]-this._sigmas[s-1]*this._sigmas[s-1]),l=$m[(r-s-1)%$m.length];this._blur(t,s-1,s,a,l)}e.autoClear=n}_blur(t,e,n,r,s){let a=this._pingPongRenderTarget;this._halfBlur(t,a,e,n,r,"latitudinal",s),this._halfBlur(a,t,n,n,r,"longitudinal",s)}_halfBlur(t,e,n,r,s,a,l){let u=this._renderer,h=this._blurMaterial;a!=="latitudinal"&&a!=="longitudinal"&&console.error("blur direction must be either latitudinal or longitudinal!");let d=3,f=new Ie(this._lodPlanes[r],h),m=h.uniforms,g=this._sizeLods[n]-1,x=isFinite(s)?Math.PI/(2*g):2*Math.PI/(2*_s-1),b=s/x,y=isFinite(s)?1+Math.floor(d*b):_s;y>_s&&console.warn(`sigmaRadians, ${s}, is too large and will clip, as it requested ${y} samples when the maximum is set to ${_s}`);let _=[],E=0;for(let N=0;N<_s;++N){let I=N/b,P=Math.exp(-I*I/2);_.push(P),N===0?E+=P:N<y&&(E+=2*P)}for(let N=0;N<_.length;N++)_[N]=_[N]/E;m.envMap.value=t.texture,m.samples.value=y,m.weights.value=_,m.latitudinal.value=a==="latitudinal",l&&(m.poleAxis.value=l);let{_lodMax:w}=this;m.dTheta.value=x,m.mipInt.value=w-n;let S=this._sizeLods[r],A=3*S*(r>w-ao?r-w+ao:0),R=4*(this._cubeSize-S);oh(e,A,R,3*S,2*S),u.setRenderTarget(e),u.render(f,yf)}};function CM(i){let t=[],e=[],n=[],r=i,s=i-ao+1+Xm.length;for(let a=0;a<s;a++){let l=Math.pow(2,r);e.push(l);let u=1/l;a>i-ao?u=Xm[a-i+ao-1]:a===0&&(u=0),n.push(u);let h=1/(l-2),d=-h,f=1+h,m=[d,d,f,d,f,f,d,d,f,f,d,f],g=6,x=6,b=3,y=2,_=1,E=new Float32Array(b*x*g),w=new Float32Array(y*x*g),S=new Float32Array(_*x*g);for(let R=0;R<g;R++){let N=R%3*2/3-1,I=R>2?0:-1,P=[N,I,0,N+2/3,I,0,N+2/3,I+1,0,N,I,0,N+2/3,I+1,0,N,I+1,0];E.set(P,b*x*R),w.set(m,y*x*R);let C=[R,R,R,R,R,R];S.set(C,_*x*R)}let A=new Be;A.setAttribute("position",new en(E,b)),A.setAttribute("uv",new en(w,y)),A.setAttribute("faceIndex",new en(S,_)),t.push(A),r>ao&&r--}return{lodPlanes:t,sizeLods:e,sigmas:n}}function Ym(i,t,e){let n=new Wi(i,t,e);return n.texture.mapping=va,n.texture.name="PMREM.cubeUv",n.scissorTest=!0,n}function oh(i,t,e,n,r){i.viewport.set(t,e,n,r),i.scissor.set(t,e,n,r)}function RM(i,t,e){let n=new Float32Array(_s),r=new K(0,1,0);return new Ei({name:"SphericalGaussianBlur",defines:{n:_s,CUBEUV_TEXEL_WIDTH:1/t,CUBEUV_TEXEL_HEIGHT:1/e,CUBEUV_MAX_MIP:`${i}.0`},uniforms:{envMap:{value:null},samples:{value:1},weights:{value:n},latitudinal:{value:!1},dTheta:{value:0},mipInt:{value:0},poleAxis:{value:r}},vertexShader:Ff(),fragmentShader:`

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
		`,blending:lr,depthTest:!1,depthWrite:!1})}function jm(){return new Ei({name:"EquirectangularToCubeUV",uniforms:{envMap:{value:null}},vertexShader:Ff(),fragmentShader:`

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
		`,blending:lr,depthTest:!1,depthWrite:!1})}function Zm(){return new Ei({name:"CubemapToCubeUV",uniforms:{envMap:{value:null},flipEnvMap:{value:-1}},vertexShader:Ff(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			uniform float flipEnvMap;

			varying vec3 vOutputDirection;

			uniform samplerCube envMap;

			void main() {

				gl_FragColor = textureCube( envMap, vec3( flipEnvMap * vOutputDirection.x, vOutputDirection.yz ) );

			}
		`,blending:lr,depthTest:!1,depthWrite:!1})}function Ff(){return`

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
	`}function PM(i){let t=new WeakMap,e=null;function n(l){if(l&&l.isTexture){let u=l.mapping,h=u===xl||u===bl,d=u===us||u===fs;if(h||d){let f=t.get(l),m=f!==void 0?f.texture.pmremVersion:0;if(l.isRenderTargetTexture&&l.pmremVersion!==m)return e===null&&(e=new ch(i)),f=h?e.fromEquirectangular(l,f):e.fromCubemap(l,f),f.texture.pmremVersion=l.pmremVersion,t.set(l,f),f.texture;if(f!==void 0)return f.texture;{let g=l.image;return h&&g&&g.height>0||d&&g&&r(g)?(e===null&&(e=new ch(i)),f=h?e.fromEquirectangular(l):e.fromCubemap(l),f.texture.pmremVersion=l.pmremVersion,t.set(l,f),l.addEventListener("dispose",s),f.texture):null}}}return l}function r(l){let u=0,h=6;for(let d=0;d<h;d++)l[d]!==void 0&&u++;return u===h}function s(l){let u=l.target;u.removeEventListener("dispose",s);let h=t.get(u);h!==void 0&&(t.delete(u),h.dispose())}function a(){t=new WeakMap,e!==null&&(e.dispose(),e=null)}return{get:n,dispose:a}}function IM(i){let t={};function e(n){if(t[n]!==void 0)return t[n];let r;switch(n){case"WEBGL_depth_texture":r=i.getExtension("WEBGL_depth_texture")||i.getExtension("MOZ_WEBGL_depth_texture")||i.getExtension("WEBKIT_WEBGL_depth_texture");break;case"EXT_texture_filter_anisotropic":r=i.getExtension("EXT_texture_filter_anisotropic")||i.getExtension("MOZ_EXT_texture_filter_anisotropic")||i.getExtension("WEBKIT_EXT_texture_filter_anisotropic");break;case"WEBGL_compressed_texture_s3tc":r=i.getExtension("WEBGL_compressed_texture_s3tc")||i.getExtension("MOZ_WEBGL_compressed_texture_s3tc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_s3tc");break;case"WEBGL_compressed_texture_pvrtc":r=i.getExtension("WEBGL_compressed_texture_pvrtc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_pvrtc");break;default:r=i.getExtension(n)}return t[n]=r,r}return{has:function(n){return e(n)!==null},init:function(){e("EXT_color_buffer_float"),e("WEBGL_clip_cull_distance"),e("OES_texture_float_linear"),e("EXT_color_buffer_half_float"),e("WEBGL_multisampled_render_to_texture"),e("WEBGL_render_shared_exponent")},get:function(n){let r=e(n);return r===null&&Js("THREE.WebGLRenderer: "+n+" extension not supported."),r}}}function DM(i,t,e,n){let r={},s=new WeakMap;function a(f){let m=f.target;m.index!==null&&t.remove(m.index);for(let x in m.attributes)t.remove(m.attributes[x]);m.removeEventListener("dispose",a),delete r[m.id];let g=s.get(m);g&&(t.remove(g),s.delete(m)),n.releaseStatesOfGeometry(m),m.isInstancedBufferGeometry===!0&&delete m._maxInstanceCount,e.memory.geometries--}function l(f,m){return r[m.id]===!0||(m.addEventListener("dispose",a),r[m.id]=!0,e.memory.geometries++),m}function u(f){let m=f.attributes;for(let g in m)t.update(m[g],i.ARRAY_BUFFER)}function h(f){let m=[],g=f.index,x=f.attributes.position,b=0;if(g!==null){let E=g.array;b=g.version;for(let w=0,S=E.length;w<S;w+=3){let A=E[w+0],R=E[w+1],N=E[w+2];m.push(A,R,R,N,N,A)}}else if(x!==void 0){let E=x.array;b=x.version;for(let w=0,S=E.length/3-1;w<S;w+=3){let A=w+0,R=w+1,N=w+2;m.push(A,R,R,N,N,A)}}else return;let y=new(pf(m)?ta:Qo)(m,1);y.version=b;let _=s.get(f);_&&t.remove(_),s.set(f,y)}function d(f){let m=s.get(f);if(m){let g=f.index;g!==null&&m.version<g.version&&h(f)}else h(f);return s.get(f)}return{get:l,update:u,getWireframeAttribute:d}}function FM(i,t,e){let n;function r(m){n=m}let s,a;function l(m){s=m.type,a=m.bytesPerElement}function u(m,g){i.drawElements(n,g,s,m*a),e.update(g,n,1)}function h(m,g,x){x!==0&&(i.drawElementsInstanced(n,g,s,m*a,x),e.update(g,n,x))}function d(m,g,x){if(x===0)return;t.get("WEBGL_multi_draw").multiDrawElementsWEBGL(n,g,0,s,m,0,x);let y=0;for(let _=0;_<x;_++)y+=g[_];e.update(y,n,1)}function f(m,g,x,b){if(x===0)return;let y=t.get("WEBGL_multi_draw");if(y===null)for(let _=0;_<m.length;_++)h(m[_]/a,g[_],b[_]);else{y.multiDrawElementsInstancedWEBGL(n,g,0,s,m,0,b,0,x);let _=0;for(let E=0;E<x;E++)_+=g[E]*b[E];e.update(_,n,1)}}this.setMode=r,this.setIndex=l,this.render=u,this.renderInstances=h,this.renderMultiDraw=d,this.renderMultiDrawInstances=f}function LM(i){let t={geometries:0,textures:0},e={frame:0,calls:0,triangles:0,points:0,lines:0};function n(s,a,l){switch(e.calls++,a){case i.TRIANGLES:e.triangles+=l*(s/3);break;case i.LINES:e.lines+=l*(s/2);break;case i.LINE_STRIP:e.lines+=l*(s-1);break;case i.LINE_LOOP:e.lines+=l*s;break;case i.POINTS:e.points+=l*s;break;default:console.error("THREE.WebGLInfo: Unknown draw mode:",a);break}}function r(){e.calls=0,e.triangles=0,e.points=0,e.lines=0}return{memory:t,render:e,programs:null,autoReset:!0,reset:r,update:n}}function UM(i,t,e){let n=new WeakMap,r=new De;function s(a,l,u){let h=a.morphTargetInfluences,d=l.morphAttributes.position||l.morphAttributes.normal||l.morphAttributes.color,f=d!==void 0?d.length:0,m=n.get(l);if(m===void 0||m.count!==f){let P=function(){N.dispose(),n.delete(l),l.removeEventListener("dispose",P)};m!==void 0&&m.texture.dispose();let g=l.morphAttributes.position!==void 0,x=l.morphAttributes.normal!==void 0,b=l.morphAttributes.color!==void 0,y=l.morphAttributes.position||[],_=l.morphAttributes.normal||[],E=l.morphAttributes.color||[],w=0;g===!0&&(w=1),x===!0&&(w=2),b===!0&&(w=3);let S=l.attributes.position.count*w,A=1;S>t.maxTextureSize&&(A=Math.ceil(S/t.maxTextureSize),S=t.maxTextureSize);let R=new Float32Array(S*A*4*f),N=new Zo(R,S,A,f);N.type=Ci,N.needsUpdate=!0;let I=w*4;for(let C=0;C<f;C++){let z=y[C],L=_[C],X=E[C],B=S*A*4*C;for(let q=0;q<z.count;q++){let W=q*I;g===!0&&(r.fromBufferAttribute(z,q),R[B+W+0]=r.x,R[B+W+1]=r.y,R[B+W+2]=r.z,R[B+W+3]=0),x===!0&&(r.fromBufferAttribute(L,q),R[B+W+4]=r.x,R[B+W+5]=r.y,R[B+W+6]=r.z,R[B+W+7]=0),b===!0&&(r.fromBufferAttribute(X,q),R[B+W+8]=r.x,R[B+W+9]=r.y,R[B+W+10]=r.z,R[B+W+11]=X.itemSize===4?r.w:1)}}m={count:f,texture:N,size:new ge(S,A)},n.set(l,m),l.addEventListener("dispose",P)}if(a.isInstancedMesh===!0&&a.morphTexture!==null)u.getUniforms().setValue(i,"morphTexture",a.morphTexture,e);else{let g=0;for(let b=0;b<h.length;b++)g+=h[b];let x=l.morphTargetsRelative?1:1-g;u.getUniforms().setValue(i,"morphTargetBaseInfluence",x),u.getUniforms().setValue(i,"morphTargetInfluences",h)}u.getUniforms().setValue(i,"morphTargetsTexture",m.texture,e),u.getUniforms().setValue(i,"morphTargetsTextureSize",m.size)}return{update:s}}function NM(i,t,e,n){let r=new WeakMap;function s(u){let h=n.render.frame,d=u.geometry,f=t.get(u,d);if(r.get(f)!==h&&(t.update(f),r.set(f,h)),u.isInstancedMesh&&(u.hasEventListener("dispose",l)===!1&&u.addEventListener("dispose",l),r.get(u)!==h&&(e.update(u.instanceMatrix,i.ARRAY_BUFFER),u.instanceColor!==null&&e.update(u.instanceColor,i.ARRAY_BUFFER),r.set(u,h))),u.isSkinnedMesh){let m=u.skeleton;r.get(m)!==h&&(m.update(),r.set(m,h))}return f}function a(){r=new WeakMap}function l(u){let h=u.target;h.removeEventListener("dispose",l),e.remove(h.instanceMatrix),h.instanceColor!==null&&e.remove(h.instanceColor)}return{update:s,dispose:a}}var gg=new An,Jm=new aa(1,1),_g=new Zo,vg=new jc,yg=new na,Km=[],Qm=[],tg=new Float32Array(16),eg=new Float32Array(9),ng=new Float32Array(4);function lo(i,t,e){let n=i[0];if(n<=0||n>0)return i;let r=t*e,s=Km[r];if(s===void 0&&(s=new Float32Array(r),Km[r]=s),t!==0){n.toArray(s,0);for(let a=1,l=0;a!==t;++a)l+=e,i[a].toArray(s,l)}return s}function Ye(i,t){if(i.length!==t.length)return!1;for(let e=0,n=i.length;e<n;e++)if(i[e]!==t[e])return!1;return!0}function je(i,t){for(let e=0,n=t.length;e<n;e++)i[e]=t[e]}function lh(i,t){let e=Qm[t];e===void 0&&(e=new Int32Array(t),Qm[t]=e);for(let n=0;n!==t;++n)e[n]=i.allocateTextureUnit();return e}function OM(i,t){let e=this.cache;e[0]!==t&&(i.uniform1f(this.addr,t),e[0]=t)}function kM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y)&&(i.uniform2f(this.addr,t.x,t.y),e[0]=t.x,e[1]=t.y);else{if(Ye(e,t))return;i.uniform2fv(this.addr,t),je(e,t)}}function BM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z)&&(i.uniform3f(this.addr,t.x,t.y,t.z),e[0]=t.x,e[1]=t.y,e[2]=t.z);else if(t.r!==void 0)(e[0]!==t.r||e[1]!==t.g||e[2]!==t.b)&&(i.uniform3f(this.addr,t.r,t.g,t.b),e[0]=t.r,e[1]=t.g,e[2]=t.b);else{if(Ye(e,t))return;i.uniform3fv(this.addr,t),je(e,t)}}function zM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z||e[3]!==t.w)&&(i.uniform4f(this.addr,t.x,t.y,t.z,t.w),e[0]=t.x,e[1]=t.y,e[2]=t.z,e[3]=t.w);else{if(Ye(e,t))return;i.uniform4fv(this.addr,t),je(e,t)}}function VM(i,t){let e=this.cache,n=t.elements;if(n===void 0){if(Ye(e,t))return;i.uniformMatrix2fv(this.addr,!1,t),je(e,t)}else{if(Ye(e,n))return;ng.set(n),i.uniformMatrix2fv(this.addr,!1,ng),je(e,n)}}function HM(i,t){let e=this.cache,n=t.elements;if(n===void 0){if(Ye(e,t))return;i.uniformMatrix3fv(this.addr,!1,t),je(e,t)}else{if(Ye(e,n))return;eg.set(n),i.uniformMatrix3fv(this.addr,!1,eg),je(e,n)}}function GM(i,t){let e=this.cache,n=t.elements;if(n===void 0){if(Ye(e,t))return;i.uniformMatrix4fv(this.addr,!1,t),je(e,t)}else{if(Ye(e,n))return;tg.set(n),i.uniformMatrix4fv(this.addr,!1,tg),je(e,n)}}function WM(i,t){let e=this.cache;e[0]!==t&&(i.uniform1i(this.addr,t),e[0]=t)}function XM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y)&&(i.uniform2i(this.addr,t.x,t.y),e[0]=t.x,e[1]=t.y);else{if(Ye(e,t))return;i.uniform2iv(this.addr,t),je(e,t)}}function qM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z)&&(i.uniform3i(this.addr,t.x,t.y,t.z),e[0]=t.x,e[1]=t.y,e[2]=t.z);else{if(Ye(e,t))return;i.uniform3iv(this.addr,t),je(e,t)}}function $M(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z||e[3]!==t.w)&&(i.uniform4i(this.addr,t.x,t.y,t.z,t.w),e[0]=t.x,e[1]=t.y,e[2]=t.z,e[3]=t.w);else{if(Ye(e,t))return;i.uniform4iv(this.addr,t),je(e,t)}}function YM(i,t){let e=this.cache;e[0]!==t&&(i.uniform1ui(this.addr,t),e[0]=t)}function jM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y)&&(i.uniform2ui(this.addr,t.x,t.y),e[0]=t.x,e[1]=t.y);else{if(Ye(e,t))return;i.uniform2uiv(this.addr,t),je(e,t)}}function ZM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z)&&(i.uniform3ui(this.addr,t.x,t.y,t.z),e[0]=t.x,e[1]=t.y,e[2]=t.z);else{if(Ye(e,t))return;i.uniform3uiv(this.addr,t),je(e,t)}}function JM(i,t){let e=this.cache;if(t.x!==void 0)(e[0]!==t.x||e[1]!==t.y||e[2]!==t.z||e[3]!==t.w)&&(i.uniform4ui(this.addr,t.x,t.y,t.z,t.w),e[0]=t.x,e[1]=t.y,e[2]=t.z,e[3]=t.w);else{if(Ye(e,t))return;i.uniform4uiv(this.addr,t),je(e,t)}}function KM(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r);let s;this.type===i.SAMPLER_2D_SHADOW?(Jm.compareFunction=ff,s=Jm):s=gg,e.setTexture2D(t||s,r)}function QM(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),e.setTexture3D(t||vg,r)}function tw(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),e.setTextureCube(t||yg,r)}function ew(i,t,e){let n=this.cache,r=e.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),e.setTexture2DArray(t||_g,r)}function nw(i){switch(i){case 5126:return OM;case 35664:return kM;case 35665:return BM;case 35666:return zM;case 35674:return VM;case 35675:return HM;case 35676:return GM;case 5124:case 35670:return WM;case 35667:case 35671:return XM;case 35668:case 35672:return qM;case 35669:case 35673:return $M;case 5125:return YM;case 36294:return jM;case 36295:return ZM;case 36296:return JM;case 35678:case 36198:case 36298:case 36306:case 35682:return KM;case 35679:case 36299:case 36307:return QM;case 35680:case 36300:case 36308:case 36293:return tw;case 36289:case 36303:case 36311:case 36292:return ew}}function iw(i,t){i.uniform1fv(this.addr,t)}function rw(i,t){let e=lo(t,this.size,2);i.uniform2fv(this.addr,e)}function sw(i,t){let e=lo(t,this.size,3);i.uniform3fv(this.addr,e)}function ow(i,t){let e=lo(t,this.size,4);i.uniform4fv(this.addr,e)}function aw(i,t){let e=lo(t,this.size,4);i.uniformMatrix2fv(this.addr,!1,e)}function cw(i,t){let e=lo(t,this.size,9);i.uniformMatrix3fv(this.addr,!1,e)}function lw(i,t){let e=lo(t,this.size,16);i.uniformMatrix4fv(this.addr,!1,e)}function hw(i,t){i.uniform1iv(this.addr,t)}function uw(i,t){i.uniform2iv(this.addr,t)}function fw(i,t){i.uniform3iv(this.addr,t)}function dw(i,t){i.uniform4iv(this.addr,t)}function pw(i,t){i.uniform1uiv(this.addr,t)}function mw(i,t){i.uniform2uiv(this.addr,t)}function gw(i,t){i.uniform3uiv(this.addr,t)}function _w(i,t){i.uniform4uiv(this.addr,t)}function vw(i,t,e){let n=this.cache,r=t.length,s=lh(e,r);Ye(n,s)||(i.uniform1iv(this.addr,s),je(n,s));for(let a=0;a!==r;++a)e.setTexture2D(t[a]||gg,s[a])}function yw(i,t,e){let n=this.cache,r=t.length,s=lh(e,r);Ye(n,s)||(i.uniform1iv(this.addr,s),je(n,s));for(let a=0;a!==r;++a)e.setTexture3D(t[a]||vg,s[a])}function xw(i,t,e){let n=this.cache,r=t.length,s=lh(e,r);Ye(n,s)||(i.uniform1iv(this.addr,s),je(n,s));for(let a=0;a!==r;++a)e.setTextureCube(t[a]||yg,s[a])}function bw(i,t,e){let n=this.cache,r=t.length,s=lh(e,r);Ye(n,s)||(i.uniform1iv(this.addr,s),je(n,s));for(let a=0;a!==r;++a)e.setTexture2DArray(t[a]||_g,s[a])}function Sw(i){switch(i){case 5126:return iw;case 35664:return rw;case 35665:return sw;case 35666:return ow;case 35674:return aw;case 35675:return cw;case 35676:return lw;case 5124:case 35670:return hw;case 35667:case 35671:return uw;case 35668:case 35672:return fw;case 35669:case 35673:return dw;case 5125:return pw;case 36294:return mw;case 36295:return gw;case 36296:return _w;case 35678:case 36198:case 36298:case 36306:case 35682:return vw;case 35679:case 36299:case 36307:return yw;case 35680:case 36300:case 36308:case 36293:return xw;case 36289:case 36303:case 36311:case 36292:return bw}}var Ef=class{constructor(t,e,n){this.id=t,this.addr=n,this.cache=[],this.type=e.type,this.setValue=nw(e.type)}},Tf=class{constructor(t,e,n){this.id=t,this.addr=n,this.cache=[],this.type=e.type,this.size=e.size,this.setValue=Sw(e.type)}},Af=class{constructor(t){this.id=t,this.seq=[],this.map={}}setValue(t,e,n){let r=this.seq;for(let s=0,a=r.length;s!==a;++s){let l=r[s];l.setValue(t,e[l.id],n)}}},wf=/(\w+)(\])?(\[|\.)?/g;function ig(i,t){i.seq.push(t),i.map[t.id]=t}function Mw(i,t,e){let n=i.name,r=n.length;for(wf.lastIndex=0;;){let s=wf.exec(n),a=wf.lastIndex,l=s[1],u=s[2]==="]",h=s[3];if(u&&(l=l|0),h===void 0||h==="["&&a+2===r){ig(e,h===void 0?new Ef(l,i,t):new Tf(l,i,t));break}else{let f=e.map[l];f===void 0&&(f=new Af(l),ig(e,f)),e=f}}}var co=class{constructor(t,e){this.seq=[],this.map={};let n=t.getProgramParameter(e,t.ACTIVE_UNIFORMS);for(let r=0;r<n;++r){let s=t.getActiveUniform(e,r),a=t.getUniformLocation(e,s.name);Mw(s,a,this)}}setValue(t,e,n,r){let s=this.map[e];s!==void 0&&s.setValue(t,n,r)}setOptional(t,e,n){let r=e[n];r!==void 0&&this.setValue(t,n,r)}static upload(t,e,n,r){for(let s=0,a=e.length;s!==a;++s){let l=e[s],u=n[l.id];u.needsUpdate!==!1&&l.setValue(t,u.value,r)}}static seqWithValue(t,e){let n=[];for(let r=0,s=t.length;r!==s;++r){let a=t[r];a.id in e&&n.push(a)}return n}};function rg(i,t,e){let n=i.createShader(t);return i.shaderSource(n,e),i.compileShader(n),n}var ww=37297,Ew=0;function Tw(i,t){let e=i.split(`
`),n=[],r=Math.max(t-6,0),s=Math.min(t+6,e.length);for(let a=r;a<s;a++){let l=a+1;n.push(`${l===t?">":" "} ${l}: ${e[a]}`)}return n.join(`
`)}var sg=new me;function Aw(i){Te._getMatrix(sg,Te.workingColorSpace,i);let t=`mat3( ${sg.elements.map(e=>e.toFixed(4))} )`;switch(Te.getTransfer(i)){case $o:return[t,"LinearTransferOETF"];case Fe:return[t,"sRGBTransferOETF"];default:return console.warn("THREE.WebGLProgram: Unsupported color space: ",i),[t,"LinearTransferOETF"]}}function og(i,t,e){let n=i.getShaderParameter(t,i.COMPILE_STATUS),s=(i.getShaderInfoLog(t)||"").trim();if(n&&s==="")return"";let a=/ERROR: 0:(\d+)/.exec(s);if(a){let l=parseInt(a[1]);return e.toUpperCase()+`

`+s+`

`+Tw(i.getShaderSource(t),l)}else return s}function Cw(i,t){let e=Aw(t);return[`vec4 ${i}( vec4 value ) {`,`	return ${e[1]}( vec4( value.rgb * ${e[0]}, value.a ) );`,"}"].join(`
`)}function Rw(i,t){let e;switch(t){case Sm:e="Linear";break;case Mm:e="Reinhard";break;case wm:e="Cineon";break;case Em:e="ACESFilmic";break;case Am:e="AgX";break;case Cm:e="Neutral";break;case Tm:e="Custom";break;default:console.warn("THREE.WebGLProgram: Unsupported toneMapping:",t),e="Linear"}return"vec3 "+i+"( vec3 color ) { return "+e+"ToneMapping( color ); }"}var ah=new K;function Pw(){Te.getLuminanceCoefficients(ah);let i=ah.x.toFixed(4),t=ah.y.toFixed(4),e=ah.z.toFixed(4);return["float luminance( const in vec3 rgb ) {",`	const vec3 weights = vec3( ${i}, ${t}, ${e} );`,"	return dot( weights, rgb );","}"].join(`
`)}function Iw(i){return[i.extensionClipCullDistance?"#extension GL_ANGLE_clip_cull_distance : require":"",i.extensionMultiDraw?"#extension GL_ANGLE_multi_draw : require":""].filter(Ea).join(`
`)}function Dw(i){let t=[];for(let e in i){let n=i[e];n!==!1&&t.push("#define "+e+" "+n)}return t.join(`
`)}function Fw(i,t){let e={},n=i.getProgramParameter(t,i.ACTIVE_ATTRIBUTES);for(let r=0;r<n;r++){let s=i.getActiveAttrib(t,r),a=s.name,l=1;s.type===i.FLOAT_MAT2&&(l=2),s.type===i.FLOAT_MAT3&&(l=3),s.type===i.FLOAT_MAT4&&(l=4),e[a]={type:s.type,location:i.getAttribLocation(t,a),locationSize:l}}return e}function Ea(i){return i!==""}function ag(i,t){let e=t.numSpotLightShadows+t.numSpotLightMaps-t.numSpotLightShadowsWithMaps;return i.replace(/NUM_DIR_LIGHTS/g,t.numDirLights).replace(/NUM_SPOT_LIGHTS/g,t.numSpotLights).replace(/NUM_SPOT_LIGHT_MAPS/g,t.numSpotLightMaps).replace(/NUM_SPOT_LIGHT_COORDS/g,e).replace(/NUM_RECT_AREA_LIGHTS/g,t.numRectAreaLights).replace(/NUM_POINT_LIGHTS/g,t.numPointLights).replace(/NUM_HEMI_LIGHTS/g,t.numHemiLights).replace(/NUM_DIR_LIGHT_SHADOWS/g,t.numDirLightShadows).replace(/NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS/g,t.numSpotLightShadowsWithMaps).replace(/NUM_SPOT_LIGHT_SHADOWS/g,t.numSpotLightShadows).replace(/NUM_POINT_LIGHT_SHADOWS/g,t.numPointLightShadows)}function cg(i,t){return i.replace(/NUM_CLIPPING_PLANES/g,t.numClippingPlanes).replace(/UNION_CLIPPING_PLANES/g,t.numClippingPlanes-t.numClipIntersection)}var Lw=/^[ \t]*#include +<([\w\d./]+)>/gm;function Cf(i){return i.replace(Lw,Nw)}var Uw=new Map;function Nw(i,t){let e=_e[t];if(e===void 0){let n=Uw.get(t);if(n!==void 0)e=_e[n],console.warn('THREE.WebGLRenderer: Shader chunk "%s" has been deprecated. Use "%s" instead.',t,n);else throw new Error("Can not resolve #include <"+t+">")}return Cf(e)}var Ow=/#pragma unroll_loop_start\s+for\s*\(\s*int\s+i\s*=\s*(\d+)\s*;\s*i\s*<\s*(\d+)\s*;\s*i\s*\+\+\s*\)\s*{([\s\S]+?)}\s+#pragma unroll_loop_end/g;function lg(i){return i.replace(Ow,kw)}function kw(i,t,e,n){let r="";for(let s=parseInt(t);s<parseInt(e);s++)r+=n.replace(/\[\s*i\s*\]/g,"[ "+s+" ]").replace(/UNROLLED_LOOP_INDEX/g,s);return r}function hg(i){let t=`precision ${i.precision} float;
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
#define LOW_PRECISION`),t}function Bw(i){let t="SHADOWMAP_TYPE_BASIC";return i.shadowMapType===Qu?t="SHADOWMAP_TYPE_PCF":i.shadowMapType===em?t="SHADOWMAP_TYPE_PCF_SOFT":i.shadowMapType===$i&&(t="SHADOWMAP_TYPE_VSM"),t}function zw(i){let t="ENVMAP_TYPE_CUBE";if(i.envMap)switch(i.envMapMode){case us:case fs:t="ENVMAP_TYPE_CUBE";break;case va:t="ENVMAP_TYPE_CUBE_UV";break}return t}function Vw(i){let t="ENVMAP_MODE_REFLECTION";return i.envMap&&i.envMapMode===fs&&(t="ENVMAP_MODE_REFRACTION"),t}function Hw(i){let t="ENVMAP_BLENDING_NONE";if(i.envMap)switch(i.combine){case yl:t="ENVMAP_BLENDING_MULTIPLY";break;case xm:t="ENVMAP_BLENDING_MIX";break;case bm:t="ENVMAP_BLENDING_ADD";break}return t}function Gw(i){let t=i.envMapCubeUVHeight;if(t===null)return null;let e=Math.log2(t)-2,n=1/t;return{texelWidth:1/(3*Math.max(Math.pow(2,e),112)),texelHeight:n,maxMip:e}}function Ww(i,t,e,n){let r=i.getContext(),s=e.defines,a=e.vertexShader,l=e.fragmentShader,u=Bw(e),h=zw(e),d=Vw(e),f=Hw(e),m=Gw(e),g=Iw(e),x=Dw(s),b=r.createProgram(),y,_,E=e.glslVersion?"#version "+e.glslVersion+`
`:"";e.isRawShaderMaterial?(y=["#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x].filter(Ea).join(`
`),y.length>0&&(y+=`
`),_=["#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x].filter(Ea).join(`
`),_.length>0&&(_+=`
`)):(y=[hg(e),"#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x,e.extensionClipCullDistance?"#define USE_CLIP_DISTANCE":"",e.batching?"#define USE_BATCHING":"",e.batchingColor?"#define USE_BATCHING_COLOR":"",e.instancing?"#define USE_INSTANCING":"",e.instancingColor?"#define USE_INSTANCING_COLOR":"",e.instancingMorph?"#define USE_INSTANCING_MORPH":"",e.useFog&&e.fog?"#define USE_FOG":"",e.useFog&&e.fogExp2?"#define FOG_EXP2":"",e.map?"#define USE_MAP":"",e.envMap?"#define USE_ENVMAP":"",e.envMap?"#define "+d:"",e.lightMap?"#define USE_LIGHTMAP":"",e.aoMap?"#define USE_AOMAP":"",e.bumpMap?"#define USE_BUMPMAP":"",e.normalMap?"#define USE_NORMALMAP":"",e.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",e.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",e.displacementMap?"#define USE_DISPLACEMENTMAP":"",e.emissiveMap?"#define USE_EMISSIVEMAP":"",e.anisotropy?"#define USE_ANISOTROPY":"",e.anisotropyMap?"#define USE_ANISOTROPYMAP":"",e.clearcoatMap?"#define USE_CLEARCOATMAP":"",e.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",e.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",e.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",e.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",e.specularMap?"#define USE_SPECULARMAP":"",e.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",e.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",e.roughnessMap?"#define USE_ROUGHNESSMAP":"",e.metalnessMap?"#define USE_METALNESSMAP":"",e.alphaMap?"#define USE_ALPHAMAP":"",e.alphaHash?"#define USE_ALPHAHASH":"",e.transmission?"#define USE_TRANSMISSION":"",e.transmissionMap?"#define USE_TRANSMISSIONMAP":"",e.thicknessMap?"#define USE_THICKNESSMAP":"",e.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",e.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",e.mapUv?"#define MAP_UV "+e.mapUv:"",e.alphaMapUv?"#define ALPHAMAP_UV "+e.alphaMapUv:"",e.lightMapUv?"#define LIGHTMAP_UV "+e.lightMapUv:"",e.aoMapUv?"#define AOMAP_UV "+e.aoMapUv:"",e.emissiveMapUv?"#define EMISSIVEMAP_UV "+e.emissiveMapUv:"",e.bumpMapUv?"#define BUMPMAP_UV "+e.bumpMapUv:"",e.normalMapUv?"#define NORMALMAP_UV "+e.normalMapUv:"",e.displacementMapUv?"#define DISPLACEMENTMAP_UV "+e.displacementMapUv:"",e.metalnessMapUv?"#define METALNESSMAP_UV "+e.metalnessMapUv:"",e.roughnessMapUv?"#define ROUGHNESSMAP_UV "+e.roughnessMapUv:"",e.anisotropyMapUv?"#define ANISOTROPYMAP_UV "+e.anisotropyMapUv:"",e.clearcoatMapUv?"#define CLEARCOATMAP_UV "+e.clearcoatMapUv:"",e.clearcoatNormalMapUv?"#define CLEARCOAT_NORMALMAP_UV "+e.clearcoatNormalMapUv:"",e.clearcoatRoughnessMapUv?"#define CLEARCOAT_ROUGHNESSMAP_UV "+e.clearcoatRoughnessMapUv:"",e.iridescenceMapUv?"#define IRIDESCENCEMAP_UV "+e.iridescenceMapUv:"",e.iridescenceThicknessMapUv?"#define IRIDESCENCE_THICKNESSMAP_UV "+e.iridescenceThicknessMapUv:"",e.sheenColorMapUv?"#define SHEEN_COLORMAP_UV "+e.sheenColorMapUv:"",e.sheenRoughnessMapUv?"#define SHEEN_ROUGHNESSMAP_UV "+e.sheenRoughnessMapUv:"",e.specularMapUv?"#define SPECULARMAP_UV "+e.specularMapUv:"",e.specularColorMapUv?"#define SPECULAR_COLORMAP_UV "+e.specularColorMapUv:"",e.specularIntensityMapUv?"#define SPECULAR_INTENSITYMAP_UV "+e.specularIntensityMapUv:"",e.transmissionMapUv?"#define TRANSMISSIONMAP_UV "+e.transmissionMapUv:"",e.thicknessMapUv?"#define THICKNESSMAP_UV "+e.thicknessMapUv:"",e.vertexTangents&&e.flatShading===!1?"#define USE_TANGENT":"",e.vertexColors?"#define USE_COLOR":"",e.vertexAlphas?"#define USE_COLOR_ALPHA":"",e.vertexUv1s?"#define USE_UV1":"",e.vertexUv2s?"#define USE_UV2":"",e.vertexUv3s?"#define USE_UV3":"",e.pointsUvs?"#define USE_POINTS_UV":"",e.flatShading?"#define FLAT_SHADED":"",e.skinning?"#define USE_SKINNING":"",e.morphTargets?"#define USE_MORPHTARGETS":"",e.morphNormals&&e.flatShading===!1?"#define USE_MORPHNORMALS":"",e.morphColors?"#define USE_MORPHCOLORS":"",e.morphTargetsCount>0?"#define MORPHTARGETS_TEXTURE_STRIDE "+e.morphTextureStride:"",e.morphTargetsCount>0?"#define MORPHTARGETS_COUNT "+e.morphTargetsCount:"",e.doubleSided?"#define DOUBLE_SIDED":"",e.flipSided?"#define FLIP_SIDED":"",e.shadowMapEnabled?"#define USE_SHADOWMAP":"",e.shadowMapEnabled?"#define "+u:"",e.sizeAttenuation?"#define USE_SIZEATTENUATION":"",e.numLightProbes>0?"#define USE_LIGHT_PROBES":"",e.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",e.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 modelMatrix;","uniform mat4 modelViewMatrix;","uniform mat4 projectionMatrix;","uniform mat4 viewMatrix;","uniform mat3 normalMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;","#ifdef USE_INSTANCING","	attribute mat4 instanceMatrix;","#endif","#ifdef USE_INSTANCING_COLOR","	attribute vec3 instanceColor;","#endif","#ifdef USE_INSTANCING_MORPH","	uniform sampler2D morphTexture;","#endif","attribute vec3 position;","attribute vec3 normal;","attribute vec2 uv;","#ifdef USE_UV1","	attribute vec2 uv1;","#endif","#ifdef USE_UV2","	attribute vec2 uv2;","#endif","#ifdef USE_UV3","	attribute vec2 uv3;","#endif","#ifdef USE_TANGENT","	attribute vec4 tangent;","#endif","#if defined( USE_COLOR_ALPHA )","	attribute vec4 color;","#elif defined( USE_COLOR )","	attribute vec3 color;","#endif","#ifdef USE_SKINNING","	attribute vec4 skinIndex;","	attribute vec4 skinWeight;","#endif",`
`].filter(Ea).join(`
`),_=[hg(e),"#define SHADER_TYPE "+e.shaderType,"#define SHADER_NAME "+e.shaderName,x,e.useFog&&e.fog?"#define USE_FOG":"",e.useFog&&e.fogExp2?"#define FOG_EXP2":"",e.alphaToCoverage?"#define ALPHA_TO_COVERAGE":"",e.map?"#define USE_MAP":"",e.matcap?"#define USE_MATCAP":"",e.envMap?"#define USE_ENVMAP":"",e.envMap?"#define "+h:"",e.envMap?"#define "+d:"",e.envMap?"#define "+f:"",m?"#define CUBEUV_TEXEL_WIDTH "+m.texelWidth:"",m?"#define CUBEUV_TEXEL_HEIGHT "+m.texelHeight:"",m?"#define CUBEUV_MAX_MIP "+m.maxMip+".0":"",e.lightMap?"#define USE_LIGHTMAP":"",e.aoMap?"#define USE_AOMAP":"",e.bumpMap?"#define USE_BUMPMAP":"",e.normalMap?"#define USE_NORMALMAP":"",e.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",e.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",e.emissiveMap?"#define USE_EMISSIVEMAP":"",e.anisotropy?"#define USE_ANISOTROPY":"",e.anisotropyMap?"#define USE_ANISOTROPYMAP":"",e.clearcoat?"#define USE_CLEARCOAT":"",e.clearcoatMap?"#define USE_CLEARCOATMAP":"",e.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",e.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",e.dispersion?"#define USE_DISPERSION":"",e.iridescence?"#define USE_IRIDESCENCE":"",e.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",e.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",e.specularMap?"#define USE_SPECULARMAP":"",e.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",e.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",e.roughnessMap?"#define USE_ROUGHNESSMAP":"",e.metalnessMap?"#define USE_METALNESSMAP":"",e.alphaMap?"#define USE_ALPHAMAP":"",e.alphaTest?"#define USE_ALPHATEST":"",e.alphaHash?"#define USE_ALPHAHASH":"",e.sheen?"#define USE_SHEEN":"",e.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",e.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",e.transmission?"#define USE_TRANSMISSION":"",e.transmissionMap?"#define USE_TRANSMISSIONMAP":"",e.thicknessMap?"#define USE_THICKNESSMAP":"",e.vertexTangents&&e.flatShading===!1?"#define USE_TANGENT":"",e.vertexColors||e.instancingColor||e.batchingColor?"#define USE_COLOR":"",e.vertexAlphas?"#define USE_COLOR_ALPHA":"",e.vertexUv1s?"#define USE_UV1":"",e.vertexUv2s?"#define USE_UV2":"",e.vertexUv3s?"#define USE_UV3":"",e.pointsUvs?"#define USE_POINTS_UV":"",e.gradientMap?"#define USE_GRADIENTMAP":"",e.flatShading?"#define FLAT_SHADED":"",e.doubleSided?"#define DOUBLE_SIDED":"",e.flipSided?"#define FLIP_SIDED":"",e.shadowMapEnabled?"#define USE_SHADOWMAP":"",e.shadowMapEnabled?"#define "+u:"",e.premultipliedAlpha?"#define PREMULTIPLIED_ALPHA":"",e.numLightProbes>0?"#define USE_LIGHT_PROBES":"",e.decodeVideoTexture?"#define DECODE_VIDEO_TEXTURE":"",e.decodeVideoTextureEmissive?"#define DECODE_VIDEO_TEXTURE_EMISSIVE":"",e.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",e.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 viewMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;",e.toneMapping!==hr?"#define TONE_MAPPING":"",e.toneMapping!==hr?_e.tonemapping_pars_fragment:"",e.toneMapping!==hr?Rw("toneMapping",e.toneMapping):"",e.dithering?"#define DITHERING":"",e.opaque?"#define OPAQUE":"",_e.colorspace_pars_fragment,Cw("linearToOutputTexel",e.outputColorSpace),Pw(),e.useDepthPacking?"#define DEPTH_PACKING "+e.depthPacking:"",`
`].filter(Ea).join(`
`)),a=Cf(a),a=ag(a,e),a=cg(a,e),l=Cf(l),l=ag(l,e),l=cg(l,e),a=lg(a),l=lg(l),e.isRawShaderMaterial!==!0&&(E=`#version 300 es
`,y=[g,"#define attribute in","#define varying out","#define texture2D texture"].join(`
`)+`
`+y,_=["#define varying in",e.glslVersion===df?"":"layout(location = 0) out highp vec4 pc_fragColor;",e.glslVersion===df?"":"#define gl_FragColor pc_fragColor","#define gl_FragDepthEXT gl_FragDepth","#define texture2D texture","#define textureCube texture","#define texture2DProj textureProj","#define texture2DLodEXT textureLod","#define texture2DProjLodEXT textureProjLod","#define textureCubeLodEXT textureLod","#define texture2DGradEXT textureGrad","#define texture2DProjGradEXT textureProjGrad","#define textureCubeGradEXT textureGrad"].join(`
`)+`
`+_);let w=E+y+a,S=E+_+l,A=rg(r,r.VERTEX_SHADER,w),R=rg(r,r.FRAGMENT_SHADER,S);r.attachShader(b,A),r.attachShader(b,R),e.index0AttributeName!==void 0?r.bindAttribLocation(b,0,e.index0AttributeName):e.morphTargets===!0&&r.bindAttribLocation(b,0,"position"),r.linkProgram(b);function N(z){if(i.debug.checkShaderErrors){let L=r.getProgramInfoLog(b)||"",X=r.getShaderInfoLog(A)||"",B=r.getShaderInfoLog(R)||"",q=L.trim(),W=X.trim(),$=B.trim(),G=!0,j=!0;if(r.getProgramParameter(b,r.LINK_STATUS)===!1)if(G=!1,typeof i.debug.onShaderError=="function")i.debug.onShaderError(r,b,A,R);else{let nt=og(r,A,"vertex"),_t=og(r,R,"fragment");console.error("THREE.WebGLProgram: Shader Error "+r.getError()+" - VALIDATE_STATUS "+r.getProgramParameter(b,r.VALIDATE_STATUS)+`

Material Name: `+z.name+`
Material Type: `+z.type+`

Program Info Log: `+q+`
`+nt+`
`+_t)}else q!==""?console.warn("THREE.WebGLProgram: Program Info Log:",q):(W===""||$==="")&&(j=!1);j&&(z.diagnostics={runnable:G,programLog:q,vertexShader:{log:W,prefix:y},fragmentShader:{log:$,prefix:_}})}r.deleteShader(A),r.deleteShader(R),I=new co(r,b),P=Fw(r,b)}let I;this.getUniforms=function(){return I===void 0&&N(this),I};let P;this.getAttributes=function(){return P===void 0&&N(this),P};let C=e.rendererExtensionParallelShaderCompile===!1;return this.isReady=function(){return C===!1&&(C=r.getProgramParameter(b,ww)),C},this.destroy=function(){n.releaseStatesOfProgram(this),r.deleteProgram(b),this.program=void 0},this.type=e.shaderType,this.name=e.shaderName,this.id=Ew++,this.cacheKey=t,this.usedTimes=1,this.program=b,this.vertexShader=A,this.fragmentShader=R,this}var Xw=0,Rf=class{constructor(){this.shaderCache=new Map,this.materialCache=new Map}update(t){let e=t.vertexShader,n=t.fragmentShader,r=this._getShaderStage(e),s=this._getShaderStage(n),a=this._getShaderCacheForMaterial(t);return a.has(r)===!1&&(a.add(r),r.usedTimes++),a.has(s)===!1&&(a.add(s),s.usedTimes++),this}remove(t){let e=this.materialCache.get(t);for(let n of e)n.usedTimes--,n.usedTimes===0&&this.shaderCache.delete(n.code);return this.materialCache.delete(t),this}getVertexShaderID(t){return this._getShaderStage(t.vertexShader).id}getFragmentShaderID(t){return this._getShaderStage(t.fragmentShader).id}dispose(){this.shaderCache.clear(),this.materialCache.clear()}_getShaderCacheForMaterial(t){let e=this.materialCache,n=e.get(t);return n===void 0&&(n=new Set,e.set(t,n)),n}_getShaderStage(t){let e=this.shaderCache,n=e.get(t);return n===void 0&&(n=new Pf(t),e.set(t,n)),n}},Pf=class{constructor(t){this.id=Xw++,this.code=t,this.usedTimes=0}};function qw(i,t,e,n,r,s,a){let l=new Ko,u=new Rf,h=new Set,d=[],f=r.logarithmicDepthBuffer,m=r.vertexTextures,g=r.precision,x={MeshDepthMaterial:"depth",MeshDistanceMaterial:"distanceRGBA",MeshNormalMaterial:"normal",MeshBasicMaterial:"basic",MeshLambertMaterial:"lambert",MeshPhongMaterial:"phong",MeshToonMaterial:"toon",MeshStandardMaterial:"physical",MeshPhysicalMaterial:"physical",MeshMatcapMaterial:"matcap",LineBasicMaterial:"basic",LineDashedMaterial:"dashed",PointsMaterial:"points",ShadowMaterial:"shadow",SpriteMaterial:"sprite"};function b(P){return h.add(P),P===0?"uv":`uv${P}`}function y(P,C,z,L,X){let B=L.fog,q=X.geometry,W=P.isMeshStandardMaterial?L.environment:null,$=(P.isMeshStandardMaterial?e:t).get(P.envMap||W),G=$&&$.mapping===va?$.image.height:null,j=x[P.type];P.precision!==null&&(g=r.getMaxPrecision(P.precision),g!==P.precision&&console.warn("THREE.WebGLProgram.getParameters:",P.precision,"not supported, using",g,"instead."));let nt=q.morphAttributes.position||q.morphAttributes.normal||q.morphAttributes.color,_t=nt!==void 0?nt.length:0,Ft=0;q.morphAttributes.position!==void 0&&(Ft=1),q.morphAttributes.normal!==void 0&&(Ft=2),q.morphAttributes.color!==void 0&&(Ft=3);let Ht,Kt,ee,at;if(j){let ve=Yi[j];Ht=ve.vertexShader,Kt=ve.fragmentShader}else Ht=P.vertexShader,Kt=P.fragmentShader,u.update(P),ee=u.getVertexShaderID(P),at=u.getFragmentShaderID(P);let ot=i.getRenderTarget(),xt=i.state.buffers.depth.getReversed(),It=X.isInstancedMesh===!0,At=X.isBatchedMesh===!0,ft=!!P.map,Pt=!!P.matcap,Y=!!$,he=!!P.aoMap,Gt=!!P.lightMap,Zt=!!P.bumpMap,Vt=!!P.normalMap,Ae=!!P.displacementMap,ht=!!P.emissiveMap,Dt=!!P.metalnessMap,fe=!!P.roughnessMap,ne=P.anisotropy>0,V=P.clearcoat>0,U=P.dispersion>0,Q=P.iridescence>0,dt=P.sheen>0,yt=P.transmission>0,st=ne&&!!P.anisotropyMap,Bt=V&&!!P.clearcoatMap,Ct=V&&!!P.clearcoatNormalMap,jt=V&&!!P.clearcoatRoughnessMap,Jt=Q&&!!P.iridescenceMap,Mt=Q&&!!P.iridescenceThicknessMap,Nt=dt&&!!P.sheenColorMap,le=dt&&!!P.sheenRoughnessMap,Qt=!!P.specularMap,Ot=!!P.specularColorMap,pe=!!P.specularIntensityMap,Z=yt&&!!P.transmissionMap,Rt=yt&&!!P.thicknessMap,Lt=!!P.gradientMap,Xt=!!P.alphaMap,Et=P.alphaTest>0,vt=!!P.alphaHash,Wt=!!P.extensions,ct=hr;P.toneMapped&&(ot===null||ot.isXRRenderTarget===!0)&&(ct=i.toneMapping);let pt={shaderID:j,shaderType:P.type,shaderName:P.name,vertexShader:Ht,fragmentShader:Kt,defines:P.defines,customVertexShaderID:ee,customFragmentShaderID:at,isRawShaderMaterial:P.isRawShaderMaterial===!0,glslVersion:P.glslVersion,precision:g,batching:At,batchingColor:At&&X._colorsTexture!==null,instancing:It,instancingColor:It&&X.instanceColor!==null,instancingMorph:It&&X.morphTexture!==null,supportsVertexTextures:m,outputColorSpace:ot===null?i.outputColorSpace:ot.isXRRenderTarget===!0?ot.texture.colorSpace:cs,alphaToCoverage:!!P.alphaToCoverage,map:ft,matcap:Pt,envMap:Y,envMapMode:Y&&$.mapping,envMapCubeUVHeight:G,aoMap:he,lightMap:Gt,bumpMap:Zt,normalMap:Vt,displacementMap:m&&Ae,emissiveMap:ht,normalMapObjectSpace:Vt&&P.normalMapType===Dm,normalMapTangentSpace:Vt&&P.normalMapType===rh,metalnessMap:Dt,roughnessMap:fe,anisotropy:ne,anisotropyMap:st,clearcoat:V,clearcoatMap:Bt,clearcoatNormalMap:Ct,clearcoatRoughnessMap:jt,dispersion:U,iridescence:Q,iridescenceMap:Jt,iridescenceThicknessMap:Mt,sheen:dt,sheenColorMap:Nt,sheenRoughnessMap:le,specularMap:Qt,specularColorMap:Ot,specularIntensityMap:pe,transmission:yt,transmissionMap:Z,thicknessMap:Rt,gradientMap:Lt,opaque:P.transparent===!1&&P.blending===os&&P.alphaToCoverage===!1,alphaMap:Xt,alphaTest:Et,alphaHash:vt,combine:P.combine,mapUv:ft&&b(P.map.channel),aoMapUv:he&&b(P.aoMap.channel),lightMapUv:Gt&&b(P.lightMap.channel),bumpMapUv:Zt&&b(P.bumpMap.channel),normalMapUv:Vt&&b(P.normalMap.channel),displacementMapUv:Ae&&b(P.displacementMap.channel),emissiveMapUv:ht&&b(P.emissiveMap.channel),metalnessMapUv:Dt&&b(P.metalnessMap.channel),roughnessMapUv:fe&&b(P.roughnessMap.channel),anisotropyMapUv:st&&b(P.anisotropyMap.channel),clearcoatMapUv:Bt&&b(P.clearcoatMap.channel),clearcoatNormalMapUv:Ct&&b(P.clearcoatNormalMap.channel),clearcoatRoughnessMapUv:jt&&b(P.clearcoatRoughnessMap.channel),iridescenceMapUv:Jt&&b(P.iridescenceMap.channel),iridescenceThicknessMapUv:Mt&&b(P.iridescenceThicknessMap.channel),sheenColorMapUv:Nt&&b(P.sheenColorMap.channel),sheenRoughnessMapUv:le&&b(P.sheenRoughnessMap.channel),specularMapUv:Qt&&b(P.specularMap.channel),specularColorMapUv:Ot&&b(P.specularColorMap.channel),specularIntensityMapUv:pe&&b(P.specularIntensityMap.channel),transmissionMapUv:Z&&b(P.transmissionMap.channel),thicknessMapUv:Rt&&b(P.thicknessMap.channel),alphaMapUv:Xt&&b(P.alphaMap.channel),vertexTangents:!!q.attributes.tangent&&(Vt||ne),vertexColors:P.vertexColors,vertexAlphas:P.vertexColors===!0&&!!q.attributes.color&&q.attributes.color.itemSize===4,pointsUvs:X.isPoints===!0&&!!q.attributes.uv&&(ft||Xt),fog:!!B,useFog:P.fog===!0,fogExp2:!!B&&B.isFogExp2,flatShading:P.flatShading===!0&&P.wireframe===!1,sizeAttenuation:P.sizeAttenuation===!0,logarithmicDepthBuffer:f,reversedDepthBuffer:xt,skinning:X.isSkinnedMesh===!0,morphTargets:q.morphAttributes.position!==void 0,morphNormals:q.morphAttributes.normal!==void 0,morphColors:q.morphAttributes.color!==void 0,morphTargetsCount:_t,morphTextureStride:Ft,numDirLights:C.directional.length,numPointLights:C.point.length,numSpotLights:C.spot.length,numSpotLightMaps:C.spotLightMap.length,numRectAreaLights:C.rectArea.length,numHemiLights:C.hemi.length,numDirLightShadows:C.directionalShadowMap.length,numPointLightShadows:C.pointShadowMap.length,numSpotLightShadows:C.spotShadowMap.length,numSpotLightShadowsWithMaps:C.numSpotLightShadowsWithMaps,numLightProbes:C.numLightProbes,numClippingPlanes:a.numPlanes,numClipIntersection:a.numIntersection,dithering:P.dithering,shadowMapEnabled:i.shadowMap.enabled&&z.length>0,shadowMapType:i.shadowMap.type,toneMapping:ct,decodeVideoTexture:ft&&P.map.isVideoTexture===!0&&Te.getTransfer(P.map.colorSpace)===Fe,decodeVideoTextureEmissive:ht&&P.emissiveMap.isVideoTexture===!0&&Te.getTransfer(P.emissiveMap.colorSpace)===Fe,premultipliedAlpha:P.premultipliedAlpha,doubleSided:P.side===Rn,flipSided:P.side===fn,useDepthPacking:P.depthPacking>=0,depthPacking:P.depthPacking||0,index0AttributeName:P.index0AttributeName,extensionClipCullDistance:Wt&&P.extensions.clipCullDistance===!0&&n.has("WEBGL_clip_cull_distance"),extensionMultiDraw:(Wt&&P.extensions.multiDraw===!0||At)&&n.has("WEBGL_multi_draw"),rendererExtensionParallelShaderCompile:n.has("KHR_parallel_shader_compile"),customProgramCacheKey:P.customProgramCacheKey()};return pt.vertexUv1s=h.has(1),pt.vertexUv2s=h.has(2),pt.vertexUv3s=h.has(3),h.clear(),pt}function _(P){let C=[];if(P.shaderID?C.push(P.shaderID):(C.push(P.customVertexShaderID),C.push(P.customFragmentShaderID)),P.defines!==void 0)for(let z in P.defines)C.push(z),C.push(P.defines[z]);return P.isRawShaderMaterial===!1&&(E(C,P),w(C,P),C.push(i.outputColorSpace)),C.push(P.customProgramCacheKey),C.join()}function E(P,C){P.push(C.precision),P.push(C.outputColorSpace),P.push(C.envMapMode),P.push(C.envMapCubeUVHeight),P.push(C.mapUv),P.push(C.alphaMapUv),P.push(C.lightMapUv),P.push(C.aoMapUv),P.push(C.bumpMapUv),P.push(C.normalMapUv),P.push(C.displacementMapUv),P.push(C.emissiveMapUv),P.push(C.metalnessMapUv),P.push(C.roughnessMapUv),P.push(C.anisotropyMapUv),P.push(C.clearcoatMapUv),P.push(C.clearcoatNormalMapUv),P.push(C.clearcoatRoughnessMapUv),P.push(C.iridescenceMapUv),P.push(C.iridescenceThicknessMapUv),P.push(C.sheenColorMapUv),P.push(C.sheenRoughnessMapUv),P.push(C.specularMapUv),P.push(C.specularColorMapUv),P.push(C.specularIntensityMapUv),P.push(C.transmissionMapUv),P.push(C.thicknessMapUv),P.push(C.combine),P.push(C.fogExp2),P.push(C.sizeAttenuation),P.push(C.morphTargetsCount),P.push(C.morphAttributeCount),P.push(C.numDirLights),P.push(C.numPointLights),P.push(C.numSpotLights),P.push(C.numSpotLightMaps),P.push(C.numHemiLights),P.push(C.numRectAreaLights),P.push(C.numDirLightShadows),P.push(C.numPointLightShadows),P.push(C.numSpotLightShadows),P.push(C.numSpotLightShadowsWithMaps),P.push(C.numLightProbes),P.push(C.shadowMapType),P.push(C.toneMapping),P.push(C.numClippingPlanes),P.push(C.numClipIntersection),P.push(C.depthPacking)}function w(P,C){l.disableAll(),C.supportsVertexTextures&&l.enable(0),C.instancing&&l.enable(1),C.instancingColor&&l.enable(2),C.instancingMorph&&l.enable(3),C.matcap&&l.enable(4),C.envMap&&l.enable(5),C.normalMapObjectSpace&&l.enable(6),C.normalMapTangentSpace&&l.enable(7),C.clearcoat&&l.enable(8),C.iridescence&&l.enable(9),C.alphaTest&&l.enable(10),C.vertexColors&&l.enable(11),C.vertexAlphas&&l.enable(12),C.vertexUv1s&&l.enable(13),C.vertexUv2s&&l.enable(14),C.vertexUv3s&&l.enable(15),C.vertexTangents&&l.enable(16),C.anisotropy&&l.enable(17),C.alphaHash&&l.enable(18),C.batching&&l.enable(19),C.dispersion&&l.enable(20),C.batchingColor&&l.enable(21),C.gradientMap&&l.enable(22),P.push(l.mask),l.disableAll(),C.fog&&l.enable(0),C.useFog&&l.enable(1),C.flatShading&&l.enable(2),C.logarithmicDepthBuffer&&l.enable(3),C.reversedDepthBuffer&&l.enable(4),C.skinning&&l.enable(5),C.morphTargets&&l.enable(6),C.morphNormals&&l.enable(7),C.morphColors&&l.enable(8),C.premultipliedAlpha&&l.enable(9),C.shadowMapEnabled&&l.enable(10),C.doubleSided&&l.enable(11),C.flipSided&&l.enable(12),C.useDepthPacking&&l.enable(13),C.dithering&&l.enable(14),C.transmission&&l.enable(15),C.sheen&&l.enable(16),C.opaque&&l.enable(17),C.pointsUvs&&l.enable(18),C.decodeVideoTexture&&l.enable(19),C.decodeVideoTextureEmissive&&l.enable(20),C.alphaToCoverage&&l.enable(21),P.push(l.mask)}function S(P){let C=x[P.type],z;if(C){let L=Yi[C];z=Gm.clone(L.uniforms)}else z=P.uniforms;return z}function A(P,C){let z;for(let L=0,X=d.length;L<X;L++){let B=d[L];if(B.cacheKey===C){z=B,++z.usedTimes;break}}return z===void 0&&(z=new Ww(i,C,P,s),d.push(z)),z}function R(P){if(--P.usedTimes===0){let C=d.indexOf(P);d[C]=d[d.length-1],d.pop(),P.destroy()}}function N(P){u.remove(P)}function I(){u.dispose()}return{getParameters:y,getProgramCacheKey:_,getUniforms:S,acquireProgram:A,releaseProgram:R,releaseShaderCache:N,programs:d,dispose:I}}function $w(){let i=new WeakMap;function t(a){return i.has(a)}function e(a){let l=i.get(a);return l===void 0&&(l={},i.set(a,l)),l}function n(a){i.delete(a)}function r(a,l,u){i.get(a)[l]=u}function s(){i=new WeakMap}return{has:t,get:e,remove:n,update:r,dispose:s}}function Yw(i,t){return i.groupOrder!==t.groupOrder?i.groupOrder-t.groupOrder:i.renderOrder!==t.renderOrder?i.renderOrder-t.renderOrder:i.material.id!==t.material.id?i.material.id-t.material.id:i.z!==t.z?i.z-t.z:i.id-t.id}function ug(i,t){return i.groupOrder!==t.groupOrder?i.groupOrder-t.groupOrder:i.renderOrder!==t.renderOrder?i.renderOrder-t.renderOrder:i.z!==t.z?t.z-i.z:i.id-t.id}function fg(){let i=[],t=0,e=[],n=[],r=[];function s(){t=0,e.length=0,n.length=0,r.length=0}function a(f,m,g,x,b,y){let _=i[t];return _===void 0?(_={id:f.id,object:f,geometry:m,material:g,groupOrder:x,renderOrder:f.renderOrder,z:b,group:y},i[t]=_):(_.id=f.id,_.object=f,_.geometry=m,_.material=g,_.groupOrder=x,_.renderOrder=f.renderOrder,_.z=b,_.group=y),t++,_}function l(f,m,g,x,b,y){let _=a(f,m,g,x,b,y);g.transmission>0?n.push(_):g.transparent===!0?r.push(_):e.push(_)}function u(f,m,g,x,b,y){let _=a(f,m,g,x,b,y);g.transmission>0?n.unshift(_):g.transparent===!0?r.unshift(_):e.unshift(_)}function h(f,m){e.length>1&&e.sort(f||Yw),n.length>1&&n.sort(m||ug),r.length>1&&r.sort(m||ug)}function d(){for(let f=t,m=i.length;f<m;f++){let g=i[f];if(g.id===null)break;g.id=null,g.object=null,g.geometry=null,g.material=null,g.group=null}}return{opaque:e,transmissive:n,transparent:r,init:s,push:l,unshift:u,finish:d,sort:h}}function jw(){let i=new WeakMap;function t(n,r){let s=i.get(n),a;return s===void 0?(a=new fg,i.set(n,[a])):r>=s.length?(a=new fg,s.push(a)):a=s[r],a}function e(){i=new WeakMap}return{get:t,dispose:e}}function Zw(){let i={};return{get:function(t){if(i[t.id]!==void 0)return i[t.id];let e;switch(t.type){case"DirectionalLight":e={direction:new K,color:new $t};break;case"SpotLight":e={position:new K,direction:new K,color:new $t,distance:0,coneCos:0,penumbraCos:0,decay:0};break;case"PointLight":e={position:new K,color:new $t,distance:0,decay:0};break;case"HemisphereLight":e={direction:new K,skyColor:new $t,groundColor:new $t};break;case"RectAreaLight":e={color:new $t,position:new K,halfWidth:new K,halfHeight:new K};break}return i[t.id]=e,e}}}function Jw(){let i={};return{get:function(t){if(i[t.id]!==void 0)return i[t.id];let e;switch(t.type){case"DirectionalLight":e={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new ge};break;case"SpotLight":e={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new ge};break;case"PointLight":e={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new ge,shadowCameraNear:1,shadowCameraFar:1e3};break}return i[t.id]=e,e}}}var Kw=0;function Qw(i,t){return(t.castShadow?2:0)-(i.castShadow?2:0)+(t.map?1:0)-(i.map?1:0)}function tE(i){let t=new Zw,e=Jw(),n={version:0,hash:{directionalLength:-1,pointLength:-1,spotLength:-1,rectAreaLength:-1,hemiLength:-1,numDirectionalShadows:-1,numPointShadows:-1,numSpotShadows:-1,numSpotMaps:-1,numLightProbes:-1},ambient:[0,0,0],probe:[],directional:[],directionalShadow:[],directionalShadowMap:[],directionalShadowMatrix:[],spot:[],spotLightMap:[],spotShadow:[],spotShadowMap:[],spotLightMatrix:[],rectArea:[],rectAreaLTC1:null,rectAreaLTC2:null,point:[],pointShadow:[],pointShadowMap:[],pointShadowMatrix:[],hemi:[],numSpotLightShadowsWithMaps:0,numLightProbes:0};for(let h=0;h<9;h++)n.probe.push(new K);let r=new K,s=new Le,a=new Le;function l(h){let d=0,f=0,m=0;for(let P=0;P<9;P++)n.probe[P].set(0,0,0);let g=0,x=0,b=0,y=0,_=0,E=0,w=0,S=0,A=0,R=0,N=0;h.sort(Qw);for(let P=0,C=h.length;P<C;P++){let z=h[P],L=z.color,X=z.intensity,B=z.distance,q=z.shadow&&z.shadow.map?z.shadow.map.texture:null;if(z.isAmbientLight)d+=L.r*X,f+=L.g*X,m+=L.b*X;else if(z.isLightProbe){for(let W=0;W<9;W++)n.probe[W].addScaledVector(z.sh.coefficients[W],X);N++}else if(z.isDirectionalLight){let W=t.get(z);if(W.color.copy(z.color).multiplyScalar(z.intensity),z.castShadow){let $=z.shadow,G=e.get(z);G.shadowIntensity=$.intensity,G.shadowBias=$.bias,G.shadowNormalBias=$.normalBias,G.shadowRadius=$.radius,G.shadowMapSize=$.mapSize,n.directionalShadow[g]=G,n.directionalShadowMap[g]=q,n.directionalShadowMatrix[g]=z.shadow.matrix,E++}n.directional[g]=W,g++}else if(z.isSpotLight){let W=t.get(z);W.position.setFromMatrixPosition(z.matrixWorld),W.color.copy(L).multiplyScalar(X),W.distance=B,W.coneCos=Math.cos(z.angle),W.penumbraCos=Math.cos(z.angle*(1-z.penumbra)),W.decay=z.decay,n.spot[b]=W;let $=z.shadow;if(z.map&&(n.spotLightMap[A]=z.map,A++,$.updateMatrices(z),z.castShadow&&R++),n.spotLightMatrix[b]=$.matrix,z.castShadow){let G=e.get(z);G.shadowIntensity=$.intensity,G.shadowBias=$.bias,G.shadowNormalBias=$.normalBias,G.shadowRadius=$.radius,G.shadowMapSize=$.mapSize,n.spotShadow[b]=G,n.spotShadowMap[b]=q,S++}b++}else if(z.isRectAreaLight){let W=t.get(z);W.color.copy(L).multiplyScalar(X),W.halfWidth.set(z.width*.5,0,0),W.halfHeight.set(0,z.height*.5,0),n.rectArea[y]=W,y++}else if(z.isPointLight){let W=t.get(z);if(W.color.copy(z.color).multiplyScalar(z.intensity),W.distance=z.distance,W.decay=z.decay,z.castShadow){let $=z.shadow,G=e.get(z);G.shadowIntensity=$.intensity,G.shadowBias=$.bias,G.shadowNormalBias=$.normalBias,G.shadowRadius=$.radius,G.shadowMapSize=$.mapSize,G.shadowCameraNear=$.camera.near,G.shadowCameraFar=$.camera.far,n.pointShadow[x]=G,n.pointShadowMap[x]=q,n.pointShadowMatrix[x]=z.shadow.matrix,w++}n.point[x]=W,x++}else if(z.isHemisphereLight){let W=t.get(z);W.skyColor.copy(z.color).multiplyScalar(X),W.groundColor.copy(z.groundColor).multiplyScalar(X),n.hemi[_]=W,_++}}y>0&&(i.has("OES_texture_float_linear")===!0?(n.rectAreaLTC1=kt.LTC_FLOAT_1,n.rectAreaLTC2=kt.LTC_FLOAT_2):(n.rectAreaLTC1=kt.LTC_HALF_1,n.rectAreaLTC2=kt.LTC_HALF_2)),n.ambient[0]=d,n.ambient[1]=f,n.ambient[2]=m;let I=n.hash;(I.directionalLength!==g||I.pointLength!==x||I.spotLength!==b||I.rectAreaLength!==y||I.hemiLength!==_||I.numDirectionalShadows!==E||I.numPointShadows!==w||I.numSpotShadows!==S||I.numSpotMaps!==A||I.numLightProbes!==N)&&(n.directional.length=g,n.spot.length=b,n.rectArea.length=y,n.point.length=x,n.hemi.length=_,n.directionalShadow.length=E,n.directionalShadowMap.length=E,n.pointShadow.length=w,n.pointShadowMap.length=w,n.spotShadow.length=S,n.spotShadowMap.length=S,n.directionalShadowMatrix.length=E,n.pointShadowMatrix.length=w,n.spotLightMatrix.length=S+A-R,n.spotLightMap.length=A,n.numSpotLightShadowsWithMaps=R,n.numLightProbes=N,I.directionalLength=g,I.pointLength=x,I.spotLength=b,I.rectAreaLength=y,I.hemiLength=_,I.numDirectionalShadows=E,I.numPointShadows=w,I.numSpotShadows=S,I.numSpotMaps=A,I.numLightProbes=N,n.version=Kw++)}function u(h,d){let f=0,m=0,g=0,x=0,b=0,y=d.matrixWorldInverse;for(let _=0,E=h.length;_<E;_++){let w=h[_];if(w.isDirectionalLight){let S=n.directional[f];S.direction.setFromMatrixPosition(w.matrixWorld),r.setFromMatrixPosition(w.target.matrixWorld),S.direction.sub(r),S.direction.transformDirection(y),f++}else if(w.isSpotLight){let S=n.spot[g];S.position.setFromMatrixPosition(w.matrixWorld),S.position.applyMatrix4(y),S.direction.setFromMatrixPosition(w.matrixWorld),r.setFromMatrixPosition(w.target.matrixWorld),S.direction.sub(r),S.direction.transformDirection(y),g++}else if(w.isRectAreaLight){let S=n.rectArea[x];S.position.setFromMatrixPosition(w.matrixWorld),S.position.applyMatrix4(y),a.identity(),s.copy(w.matrixWorld),s.premultiply(y),a.extractRotation(s),S.halfWidth.set(w.width*.5,0,0),S.halfHeight.set(0,w.height*.5,0),S.halfWidth.applyMatrix4(a),S.halfHeight.applyMatrix4(a),x++}else if(w.isPointLight){let S=n.point[m];S.position.setFromMatrixPosition(w.matrixWorld),S.position.applyMatrix4(y),m++}else if(w.isHemisphereLight){let S=n.hemi[b];S.direction.setFromMatrixPosition(w.matrixWorld),S.direction.transformDirection(y),b++}}}return{setup:l,setupView:u,state:n}}function dg(i){let t=new tE(i),e=[],n=[];function r(d){h.camera=d,e.length=0,n.length=0}function s(d){e.push(d)}function a(d){n.push(d)}function l(){t.setup(e)}function u(d){t.setupView(e,d)}let h={lightsArray:e,shadowsArray:n,camera:null,lights:t,transmissionRenderTarget:{}};return{init:r,state:h,setupLights:l,setupLightsView:u,pushLight:s,pushShadow:a}}function eE(i){let t=new WeakMap;function e(r,s=0){let a=t.get(r),l;return a===void 0?(l=new dg(i),t.set(r,[l])):s>=a.length?(l=new dg(i),a.push(l)):l=a[s],l}function n(){t=new WeakMap}return{get:e,dispose:n}}var nE=`void main() {
	gl_Position = vec4( position, 1.0 );
}`,iE=`uniform sampler2D shadow_pass;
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
}`;function rE(i,t,e){let n=new to,r=new ge,s=new ge,a=new De,l=new Qc({depthPacking:Im}),u=new tl,h={},d=e.maxTextureSize,f={[Mi]:fn,[fn]:Mi,[Rn]:Rn},m=new Ei({defines:{VSM_SAMPLES:8},uniforms:{shadow_pass:{value:null},resolution:{value:new ge},radius:{value:4}},vertexShader:nE,fragmentShader:iE}),g=m.clone();g.defines.HORIZONTAL_PASS=1;let x=new Be;x.setAttribute("position",new en(new Float32Array([-1,-1,.5,3,-1,.5,-1,3,.5]),3));let b=new Ie(x,m),y=this;this.enabled=!1,this.autoUpdate=!0,this.needsUpdate=!1,this.type=Qu;let _=this.type;this.render=function(R,N,I){if(y.enabled===!1||y.autoUpdate===!1&&y.needsUpdate===!1||R.length===0)return;let P=i.getRenderTarget(),C=i.getActiveCubeFace(),z=i.getActiveMipmapLevel(),L=i.state;L.setBlending(lr),L.buffers.depth.getReversed()===!0?L.buffers.color.setClear(0,0,0,0):L.buffers.color.setClear(1,1,1,1),L.buffers.depth.setTest(!0),L.setScissorTest(!1);let X=_!==$i&&this.type===$i,B=_===$i&&this.type!==$i;for(let q=0,W=R.length;q<W;q++){let $=R[q],G=$.shadow;if(G===void 0){console.warn("THREE.WebGLShadowMap:",$,"has no shadow.");continue}if(G.autoUpdate===!1&&G.needsUpdate===!1)continue;r.copy(G.mapSize);let j=G.getFrameExtents();if(r.multiply(j),s.copy(G.mapSize),(r.x>d||r.y>d)&&(r.x>d&&(s.x=Math.floor(d/j.x),r.x=s.x*j.x,G.mapSize.x=s.x),r.y>d&&(s.y=Math.floor(d/j.y),r.y=s.y*j.y,G.mapSize.y=s.y)),G.map===null||X===!0||B===!0){let _t=this.type!==$i?{minFilter:Un,magFilter:Un}:{};G.map!==null&&G.map.dispose(),G.map=new Wi(r.x,r.y,_t),G.map.texture.name=$.name+".shadowMap",G.camera.updateProjectionMatrix()}i.setRenderTarget(G.map),i.clear();let nt=G.getViewportCount();for(let _t=0;_t<nt;_t++){let Ft=G.getViewport(_t);a.set(s.x*Ft.x,s.y*Ft.y,s.x*Ft.z,s.y*Ft.w),L.viewport(a),G.updateMatrices($,_t),n=G.getFrustum(),S(N,I,G.camera,$,this.type)}G.isPointLightShadow!==!0&&this.type===$i&&E(G,I),G.needsUpdate=!1}_=this.type,y.needsUpdate=!1,i.setRenderTarget(P,C,z)};function E(R,N){let I=t.update(b);m.defines.VSM_SAMPLES!==R.blurSamples&&(m.defines.VSM_SAMPLES=R.blurSamples,g.defines.VSM_SAMPLES=R.blurSamples,m.needsUpdate=!0,g.needsUpdate=!0),R.mapPass===null&&(R.mapPass=new Wi(r.x,r.y)),m.uniforms.shadow_pass.value=R.map.texture,m.uniforms.resolution.value=R.mapSize,m.uniforms.radius.value=R.radius,i.setRenderTarget(R.mapPass),i.clear(),i.renderBufferDirect(N,null,I,m,b,null),g.uniforms.shadow_pass.value=R.mapPass.texture,g.uniforms.resolution.value=R.mapSize,g.uniforms.radius.value=R.radius,i.setRenderTarget(R.map),i.clear(),i.renderBufferDirect(N,null,I,g,b,null)}function w(R,N,I,P){let C=null,z=I.isPointLight===!0?R.customDistanceMaterial:R.customDepthMaterial;if(z!==void 0)C=z;else if(C=I.isPointLight===!0?u:l,i.localClippingEnabled&&N.clipShadows===!0&&Array.isArray(N.clippingPlanes)&&N.clippingPlanes.length!==0||N.displacementMap&&N.displacementScale!==0||N.alphaMap&&N.alphaTest>0||N.map&&N.alphaTest>0||N.alphaToCoverage===!0){let L=C.uuid,X=N.uuid,B=h[L];B===void 0&&(B={},h[L]=B);let q=B[X];q===void 0&&(q=C.clone(),B[X]=q,N.addEventListener("dispose",A)),C=q}if(C.visible=N.visible,C.wireframe=N.wireframe,P===$i?C.side=N.shadowSide!==null?N.shadowSide:N.side:C.side=N.shadowSide!==null?N.shadowSide:f[N.side],C.alphaMap=N.alphaMap,C.alphaTest=N.alphaToCoverage===!0?.5:N.alphaTest,C.map=N.map,C.clipShadows=N.clipShadows,C.clippingPlanes=N.clippingPlanes,C.clipIntersection=N.clipIntersection,C.displacementMap=N.displacementMap,C.displacementScale=N.displacementScale,C.displacementBias=N.displacementBias,C.wireframeLinewidth=N.wireframeLinewidth,C.linewidth=N.linewidth,I.isPointLight===!0&&C.isMeshDistanceMaterial===!0){let L=i.properties.get(C);L.light=I}return C}function S(R,N,I,P,C){if(R.visible===!1)return;if(R.layers.test(N.layers)&&(R.isMesh||R.isLine||R.isPoints)&&(R.castShadow||R.receiveShadow&&C===$i)&&(!R.frustumCulled||n.intersectsObject(R))){R.modelViewMatrix.multiplyMatrices(I.matrixWorldInverse,R.matrixWorld);let X=t.update(R),B=R.material;if(Array.isArray(B)){let q=X.groups;for(let W=0,$=q.length;W<$;W++){let G=q[W],j=B[G.materialIndex];if(j&&j.visible){let nt=w(R,j,P,C);R.onBeforeShadow(i,R,N,I,X,nt,G),i.renderBufferDirect(I,null,X,nt,R,G),R.onAfterShadow(i,R,N,I,X,nt,G)}}}else if(B.visible){let q=w(R,B,P,C);R.onBeforeShadow(i,R,N,I,X,q,null),i.renderBufferDirect(I,null,X,q,R,null),R.onAfterShadow(i,R,N,I,X,q,null)}}let L=R.children;for(let X=0,B=L.length;X<B;X++)S(L[X],N,I,P,C)}function A(R){R.target.removeEventListener("dispose",A);for(let I in h){let P=h[I],C=R.target.uuid;C in P&&(P[C].dispose(),delete P[C])}}}var sE={[fl]:dl,[pl]:_l,[ml]:vl,[as]:gl,[dl]:fl,[_l]:pl,[vl]:ml,[gl]:as};function oE(i,t){function e(){let Z=!1,Rt=new De,Lt=null,Xt=new De(0,0,0,0);return{setMask:function(Et){Lt!==Et&&!Z&&(i.colorMask(Et,Et,Et,Et),Lt=Et)},setLocked:function(Et){Z=Et},setClear:function(Et,vt,Wt,ct,pt){pt===!0&&(Et*=ct,vt*=ct,Wt*=ct),Rt.set(Et,vt,Wt,ct),Xt.equals(Rt)===!1&&(i.clearColor(Et,vt,Wt,ct),Xt.copy(Rt))},reset:function(){Z=!1,Lt=null,Xt.set(-1,0,0,0)}}}function n(){let Z=!1,Rt=!1,Lt=null,Xt=null,Et=null;return{setReversed:function(vt){if(Rt!==vt){let Wt=t.get("EXT_clip_control");vt?Wt.clipControlEXT(Wt.LOWER_LEFT_EXT,Wt.ZERO_TO_ONE_EXT):Wt.clipControlEXT(Wt.LOWER_LEFT_EXT,Wt.NEGATIVE_ONE_TO_ONE_EXT),Rt=vt;let ct=Et;Et=null,this.setClear(ct)}},getReversed:function(){return Rt},setTest:function(vt){vt?ot(i.DEPTH_TEST):xt(i.DEPTH_TEST)},setMask:function(vt){Lt!==vt&&!Z&&(i.depthMask(vt),Lt=vt)},setFunc:function(vt){if(Rt&&(vt=sE[vt]),Xt!==vt){switch(vt){case fl:i.depthFunc(i.NEVER);break;case dl:i.depthFunc(i.ALWAYS);break;case pl:i.depthFunc(i.LESS);break;case as:i.depthFunc(i.LEQUAL);break;case ml:i.depthFunc(i.EQUAL);break;case gl:i.depthFunc(i.GEQUAL);break;case _l:i.depthFunc(i.GREATER);break;case vl:i.depthFunc(i.NOTEQUAL);break;default:i.depthFunc(i.LEQUAL)}Xt=vt}},setLocked:function(vt){Z=vt},setClear:function(vt){Et!==vt&&(Rt&&(vt=1-vt),i.clearDepth(vt),Et=vt)},reset:function(){Z=!1,Lt=null,Xt=null,Et=null,Rt=!1}}}function r(){let Z=!1,Rt=null,Lt=null,Xt=null,Et=null,vt=null,Wt=null,ct=null,pt=null;return{setTest:function(ve){Z||(ve?ot(i.STENCIL_TEST):xt(i.STENCIL_TEST))},setMask:function(ve){Rt!==ve&&!Z&&(i.stencilMask(ve),Rt=ve)},setFunc:function(ve,jn,nn){(Lt!==ve||Xt!==jn||Et!==nn)&&(i.stencilFunc(ve,jn,nn),Lt=ve,Xt=jn,Et=nn)},setOp:function(ve,jn,nn){(vt!==ve||Wt!==jn||ct!==nn)&&(i.stencilOp(ve,jn,nn),vt=ve,Wt=jn,ct=nn)},setLocked:function(ve){Z=ve},setClear:function(ve){pt!==ve&&(i.clearStencil(ve),pt=ve)},reset:function(){Z=!1,Rt=null,Lt=null,Xt=null,Et=null,vt=null,Wt=null,ct=null,pt=null}}}let s=new e,a=new n,l=new r,u=new WeakMap,h=new WeakMap,d={},f={},m=new WeakMap,g=[],x=null,b=!1,y=null,_=null,E=null,w=null,S=null,A=null,R=null,N=new $t(0,0,0),I=0,P=!1,C=null,z=null,L=null,X=null,B=null,q=i.getParameter(i.MAX_COMBINED_TEXTURE_IMAGE_UNITS),W=!1,$=0,G=i.getParameter(i.VERSION);G.indexOf("WebGL")!==-1?($=parseFloat(/^WebGL (\d)/.exec(G)[1]),W=$>=1):G.indexOf("OpenGL ES")!==-1&&($=parseFloat(/^OpenGL ES (\d)/.exec(G)[1]),W=$>=2);let j=null,nt={},_t=i.getParameter(i.SCISSOR_BOX),Ft=i.getParameter(i.VIEWPORT),Ht=new De().fromArray(_t),Kt=new De().fromArray(Ft);function ee(Z,Rt,Lt,Xt){let Et=new Uint8Array(4),vt=i.createTexture();i.bindTexture(Z,vt),i.texParameteri(Z,i.TEXTURE_MIN_FILTER,i.NEAREST),i.texParameteri(Z,i.TEXTURE_MAG_FILTER,i.NEAREST);for(let Wt=0;Wt<Lt;Wt++)Z===i.TEXTURE_3D||Z===i.TEXTURE_2D_ARRAY?i.texImage3D(Rt,0,i.RGBA,1,1,Xt,0,i.RGBA,i.UNSIGNED_BYTE,Et):i.texImage2D(Rt+Wt,0,i.RGBA,1,1,0,i.RGBA,i.UNSIGNED_BYTE,Et);return vt}let at={};at[i.TEXTURE_2D]=ee(i.TEXTURE_2D,i.TEXTURE_2D,1),at[i.TEXTURE_CUBE_MAP]=ee(i.TEXTURE_CUBE_MAP,i.TEXTURE_CUBE_MAP_POSITIVE_X,6),at[i.TEXTURE_2D_ARRAY]=ee(i.TEXTURE_2D_ARRAY,i.TEXTURE_2D_ARRAY,1,1),at[i.TEXTURE_3D]=ee(i.TEXTURE_3D,i.TEXTURE_3D,1,1),s.setClear(0,0,0,1),a.setClear(1),l.setClear(0),ot(i.DEPTH_TEST),a.setFunc(as),Zt(!1),Vt(Ku),ot(i.CULL_FACE),he(lr);function ot(Z){d[Z]!==!0&&(i.enable(Z),d[Z]=!0)}function xt(Z){d[Z]!==!1&&(i.disable(Z),d[Z]=!1)}function It(Z,Rt){return f[Z]!==Rt?(i.bindFramebuffer(Z,Rt),f[Z]=Rt,Z===i.DRAW_FRAMEBUFFER&&(f[i.FRAMEBUFFER]=Rt),Z===i.FRAMEBUFFER&&(f[i.DRAW_FRAMEBUFFER]=Rt),!0):!1}function At(Z,Rt){let Lt=g,Xt=!1;if(Z){Lt=m.get(Rt),Lt===void 0&&(Lt=[],m.set(Rt,Lt));let Et=Z.textures;if(Lt.length!==Et.length||Lt[0]!==i.COLOR_ATTACHMENT0){for(let vt=0,Wt=Et.length;vt<Wt;vt++)Lt[vt]=i.COLOR_ATTACHMENT0+vt;Lt.length=Et.length,Xt=!0}}else Lt[0]!==i.BACK&&(Lt[0]=i.BACK,Xt=!0);Xt&&i.drawBuffers(Lt)}function ft(Z){return x!==Z?(i.useProgram(Z),x=Z,!0):!1}let Pt={[Er]:i.FUNC_ADD,[im]:i.FUNC_SUBTRACT,[rm]:i.FUNC_REVERSE_SUBTRACT};Pt[sm]=i.MIN,Pt[om]=i.MAX;let Y={[am]:i.ZERO,[cm]:i.ONE,[lm]:i.SRC_COLOR,[Hc]:i.SRC_ALPHA,[mm]:i.SRC_ALPHA_SATURATE,[dm]:i.DST_COLOR,[um]:i.DST_ALPHA,[hm]:i.ONE_MINUS_SRC_COLOR,[Gc]:i.ONE_MINUS_SRC_ALPHA,[pm]:i.ONE_MINUS_DST_COLOR,[fm]:i.ONE_MINUS_DST_ALPHA,[gm]:i.CONSTANT_COLOR,[_m]:i.ONE_MINUS_CONSTANT_COLOR,[vm]:i.CONSTANT_ALPHA,[ym]:i.ONE_MINUS_CONSTANT_ALPHA};function he(Z,Rt,Lt,Xt,Et,vt,Wt,ct,pt,ve){if(Z===lr){b===!0&&(xt(i.BLEND),b=!1);return}if(b===!1&&(ot(i.BLEND),b=!0),Z!==nm){if(Z!==y||ve!==P){if((_!==Er||S!==Er)&&(i.blendEquation(i.FUNC_ADD),_=Er,S=Er),ve)switch(Z){case os:i.blendFuncSeparate(i.ONE,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case tf:i.blendFunc(i.ONE,i.ONE);break;case ef:i.blendFuncSeparate(i.ZERO,i.ONE_MINUS_SRC_COLOR,i.ZERO,i.ONE);break;case nf:i.blendFuncSeparate(i.DST_COLOR,i.ONE_MINUS_SRC_ALPHA,i.ZERO,i.ONE);break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}else switch(Z){case os:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case tf:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE,i.ONE,i.ONE);break;case ef:console.error("THREE.WebGLState: SubtractiveBlending requires material.premultipliedAlpha = true");break;case nf:console.error("THREE.WebGLState: MultiplyBlending requires material.premultipliedAlpha = true");break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}E=null,w=null,A=null,R=null,N.set(0,0,0),I=0,y=Z,P=ve}return}Et=Et||Rt,vt=vt||Lt,Wt=Wt||Xt,(Rt!==_||Et!==S)&&(i.blendEquationSeparate(Pt[Rt],Pt[Et]),_=Rt,S=Et),(Lt!==E||Xt!==w||vt!==A||Wt!==R)&&(i.blendFuncSeparate(Y[Lt],Y[Xt],Y[vt],Y[Wt]),E=Lt,w=Xt,A=vt,R=Wt),(ct.equals(N)===!1||pt!==I)&&(i.blendColor(ct.r,ct.g,ct.b,pt),N.copy(ct),I=pt),y=Z,P=!1}function Gt(Z,Rt){Z.side===Rn?xt(i.CULL_FACE):ot(i.CULL_FACE);let Lt=Z.side===fn;Rt&&(Lt=!Lt),Zt(Lt),Z.blending===os&&Z.transparent===!1?he(lr):he(Z.blending,Z.blendEquation,Z.blendSrc,Z.blendDst,Z.blendEquationAlpha,Z.blendSrcAlpha,Z.blendDstAlpha,Z.blendColor,Z.blendAlpha,Z.premultipliedAlpha),a.setFunc(Z.depthFunc),a.setTest(Z.depthTest),a.setMask(Z.depthWrite),s.setMask(Z.colorWrite);let Xt=Z.stencilWrite;l.setTest(Xt),Xt&&(l.setMask(Z.stencilWriteMask),l.setFunc(Z.stencilFunc,Z.stencilRef,Z.stencilFuncMask),l.setOp(Z.stencilFail,Z.stencilZFail,Z.stencilZPass)),ht(Z.polygonOffset,Z.polygonOffsetFactor,Z.polygonOffsetUnits),Z.alphaToCoverage===!0?ot(i.SAMPLE_ALPHA_TO_COVERAGE):xt(i.SAMPLE_ALPHA_TO_COVERAGE)}function Zt(Z){C!==Z&&(Z?i.frontFace(i.CW):i.frontFace(i.CCW),C=Z)}function Vt(Z){Z!==Qp?(ot(i.CULL_FACE),Z!==z&&(Z===Ku?i.cullFace(i.BACK):Z===tm?i.cullFace(i.FRONT):i.cullFace(i.FRONT_AND_BACK))):xt(i.CULL_FACE),z=Z}function Ae(Z){Z!==L&&(W&&i.lineWidth(Z),L=Z)}function ht(Z,Rt,Lt){Z?(ot(i.POLYGON_OFFSET_FILL),(X!==Rt||B!==Lt)&&(i.polygonOffset(Rt,Lt),X=Rt,B=Lt)):xt(i.POLYGON_OFFSET_FILL)}function Dt(Z){Z?ot(i.SCISSOR_TEST):xt(i.SCISSOR_TEST)}function fe(Z){Z===void 0&&(Z=i.TEXTURE0+q-1),j!==Z&&(i.activeTexture(Z),j=Z)}function ne(Z,Rt,Lt){Lt===void 0&&(j===null?Lt=i.TEXTURE0+q-1:Lt=j);let Xt=nt[Lt];Xt===void 0&&(Xt={type:void 0,texture:void 0},nt[Lt]=Xt),(Xt.type!==Z||Xt.texture!==Rt)&&(j!==Lt&&(i.activeTexture(Lt),j=Lt),i.bindTexture(Z,Rt||at[Z]),Xt.type=Z,Xt.texture=Rt)}function V(){let Z=nt[j];Z!==void 0&&Z.type!==void 0&&(i.bindTexture(Z.type,null),Z.type=void 0,Z.texture=void 0)}function U(){try{i.compressedTexImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Q(){try{i.compressedTexImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function dt(){try{i.texSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function yt(){try{i.texSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function st(){try{i.compressedTexSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Bt(){try{i.compressedTexSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Ct(){try{i.texStorage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function jt(){try{i.texStorage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Jt(){try{i.texImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Mt(){try{i.texImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Nt(Z){Ht.equals(Z)===!1&&(i.scissor(Z.x,Z.y,Z.z,Z.w),Ht.copy(Z))}function le(Z){Kt.equals(Z)===!1&&(i.viewport(Z.x,Z.y,Z.z,Z.w),Kt.copy(Z))}function Qt(Z,Rt){let Lt=h.get(Rt);Lt===void 0&&(Lt=new WeakMap,h.set(Rt,Lt));let Xt=Lt.get(Z);Xt===void 0&&(Xt=i.getUniformBlockIndex(Rt,Z.name),Lt.set(Z,Xt))}function Ot(Z,Rt){let Xt=h.get(Rt).get(Z);u.get(Rt)!==Xt&&(i.uniformBlockBinding(Rt,Xt,Z.__bindingPointIndex),u.set(Rt,Xt))}function pe(){i.disable(i.BLEND),i.disable(i.CULL_FACE),i.disable(i.DEPTH_TEST),i.disable(i.POLYGON_OFFSET_FILL),i.disable(i.SCISSOR_TEST),i.disable(i.STENCIL_TEST),i.disable(i.SAMPLE_ALPHA_TO_COVERAGE),i.blendEquation(i.FUNC_ADD),i.blendFunc(i.ONE,i.ZERO),i.blendFuncSeparate(i.ONE,i.ZERO,i.ONE,i.ZERO),i.blendColor(0,0,0,0),i.colorMask(!0,!0,!0,!0),i.clearColor(0,0,0,0),i.depthMask(!0),i.depthFunc(i.LESS),a.setReversed(!1),i.clearDepth(1),i.stencilMask(4294967295),i.stencilFunc(i.ALWAYS,0,4294967295),i.stencilOp(i.KEEP,i.KEEP,i.KEEP),i.clearStencil(0),i.cullFace(i.BACK),i.frontFace(i.CCW),i.polygonOffset(0,0),i.activeTexture(i.TEXTURE0),i.bindFramebuffer(i.FRAMEBUFFER,null),i.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),i.bindFramebuffer(i.READ_FRAMEBUFFER,null),i.useProgram(null),i.lineWidth(1),i.scissor(0,0,i.canvas.width,i.canvas.height),i.viewport(0,0,i.canvas.width,i.canvas.height),d={},j=null,nt={},f={},m=new WeakMap,g=[],x=null,b=!1,y=null,_=null,E=null,w=null,S=null,A=null,R=null,N=new $t(0,0,0),I=0,P=!1,C=null,z=null,L=null,X=null,B=null,Ht.set(0,0,i.canvas.width,i.canvas.height),Kt.set(0,0,i.canvas.width,i.canvas.height),s.reset(),a.reset(),l.reset()}return{buffers:{color:s,depth:a,stencil:l},enable:ot,disable:xt,bindFramebuffer:It,drawBuffers:At,useProgram:ft,setBlending:he,setMaterial:Gt,setFlipSided:Zt,setCullFace:Vt,setLineWidth:Ae,setPolygonOffset:ht,setScissorTest:Dt,activeTexture:fe,bindTexture:ne,unbindTexture:V,compressedTexImage2D:U,compressedTexImage3D:Q,texImage2D:Jt,texImage3D:Mt,updateUBOMapping:Qt,uniformBlockBinding:Ot,texStorage2D:Ct,texStorage3D:jt,texSubImage2D:dt,texSubImage3D:yt,compressedTexSubImage2D:st,compressedTexSubImage3D:Bt,scissor:Nt,viewport:le,reset:pe}}function aE(i,t,e,n,r,s,a){let l=t.has("WEBGL_multisampled_render_to_texture")?t.get("WEBGL_multisampled_render_to_texture"):null,u=typeof navigator>"u"?!1:/OculusBrowser/g.test(navigator.userAgent),h=new ge,d=new WeakMap,f,m=new WeakMap,g=!1;try{g=typeof OffscreenCanvas<"u"&&new OffscreenCanvas(1,1).getContext("2d")!==null}catch{}function x(V,U){return g?new OffscreenCanvas(V,U):jo("canvas")}function b(V,U,Q){let dt=1,yt=ne(V);if((yt.width>Q||yt.height>Q)&&(dt=Q/Math.max(yt.width,yt.height)),dt<1)if(typeof HTMLImageElement<"u"&&V instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&V instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&V instanceof ImageBitmap||typeof VideoFrame<"u"&&V instanceof VideoFrame){let st=Math.floor(dt*yt.width),Bt=Math.floor(dt*yt.height);f===void 0&&(f=x(st,Bt));let Ct=U?x(st,Bt):f;return Ct.width=st,Ct.height=Bt,Ct.getContext("2d").drawImage(V,0,0,st,Bt),console.warn("THREE.WebGLRenderer: Texture has been resized from ("+yt.width+"x"+yt.height+") to ("+st+"x"+Bt+")."),Ct}else return"data"in V&&console.warn("THREE.WebGLRenderer: Image in DataTexture is too big ("+yt.width+"x"+yt.height+")."),V;return V}function y(V){return V.generateMipmaps}function _(V){i.generateMipmap(V)}function E(V){return V.isWebGLCubeRenderTarget?i.TEXTURE_CUBE_MAP:V.isWebGL3DRenderTarget?i.TEXTURE_3D:V.isWebGLArrayRenderTarget||V.isCompressedArrayTexture?i.TEXTURE_2D_ARRAY:i.TEXTURE_2D}function w(V,U,Q,dt,yt=!1){if(V!==null){if(i[V]!==void 0)return i[V];console.warn("THREE.WebGLRenderer: Attempt to use non-existing WebGL internal format '"+V+"'")}let st=U;if(U===i.RED&&(Q===i.FLOAT&&(st=i.R32F),Q===i.HALF_FLOAT&&(st=i.R16F),Q===i.UNSIGNED_BYTE&&(st=i.R8)),U===i.RED_INTEGER&&(Q===i.UNSIGNED_BYTE&&(st=i.R8UI),Q===i.UNSIGNED_SHORT&&(st=i.R16UI),Q===i.UNSIGNED_INT&&(st=i.R32UI),Q===i.BYTE&&(st=i.R8I),Q===i.SHORT&&(st=i.R16I),Q===i.INT&&(st=i.R32I)),U===i.RG&&(Q===i.FLOAT&&(st=i.RG32F),Q===i.HALF_FLOAT&&(st=i.RG16F),Q===i.UNSIGNED_BYTE&&(st=i.RG8)),U===i.RG_INTEGER&&(Q===i.UNSIGNED_BYTE&&(st=i.RG8UI),Q===i.UNSIGNED_SHORT&&(st=i.RG16UI),Q===i.UNSIGNED_INT&&(st=i.RG32UI),Q===i.BYTE&&(st=i.RG8I),Q===i.SHORT&&(st=i.RG16I),Q===i.INT&&(st=i.RG32I)),U===i.RGB_INTEGER&&(Q===i.UNSIGNED_BYTE&&(st=i.RGB8UI),Q===i.UNSIGNED_SHORT&&(st=i.RGB16UI),Q===i.UNSIGNED_INT&&(st=i.RGB32UI),Q===i.BYTE&&(st=i.RGB8I),Q===i.SHORT&&(st=i.RGB16I),Q===i.INT&&(st=i.RGB32I)),U===i.RGBA_INTEGER&&(Q===i.UNSIGNED_BYTE&&(st=i.RGBA8UI),Q===i.UNSIGNED_SHORT&&(st=i.RGBA16UI),Q===i.UNSIGNED_INT&&(st=i.RGBA32UI),Q===i.BYTE&&(st=i.RGBA8I),Q===i.SHORT&&(st=i.RGBA16I),Q===i.INT&&(st=i.RGBA32I)),U===i.RGB&&(Q===i.UNSIGNED_INT_5_9_9_9_REV&&(st=i.RGB9_E5),Q===i.UNSIGNED_INT_10F_11F_11F_REV&&(st=i.R11F_G11F_B10F)),U===i.RGBA){let Bt=yt?$o:Te.getTransfer(dt);Q===i.FLOAT&&(st=i.RGBA32F),Q===i.HALF_FLOAT&&(st=i.RGBA16F),Q===i.UNSIGNED_BYTE&&(st=Bt===Fe?i.SRGB8_ALPHA8:i.RGBA8),Q===i.UNSIGNED_SHORT_4_4_4_4&&(st=i.RGBA4),Q===i.UNSIGNED_SHORT_5_5_5_1&&(st=i.RGB5_A1)}return(st===i.R16F||st===i.R32F||st===i.RG16F||st===i.RG32F||st===i.RGBA16F||st===i.RGBA32F)&&t.get("EXT_color_buffer_float"),st}function S(V,U){let Q;return V?U===null||U===Ir||U===ro?Q=i.DEPTH24_STENCIL8:U===Ci?Q=i.DEPTH32F_STENCIL8:U===no&&(Q=i.DEPTH24_STENCIL8,console.warn("DepthTexture: 16 bit depth attachment is not supported with stencil. Using 24-bit attachment.")):U===null||U===Ir||U===ro?Q=i.DEPTH_COMPONENT24:U===Ci?Q=i.DEPTH_COMPONENT32F:U===no&&(Q=i.DEPTH_COMPONENT16),Q}function A(V,U){return y(V)===!0||V.isFramebufferTexture&&V.minFilter!==Un&&V.minFilter!==Tn?Math.log2(Math.max(U.width,U.height))+1:V.mipmaps!==void 0&&V.mipmaps.length>0?V.mipmaps.length:V.isCompressedTexture&&Array.isArray(V.image)?U.mipmaps.length:1}function R(V){let U=V.target;U.removeEventListener("dispose",R),I(U),U.isVideoTexture&&d.delete(U)}function N(V){let U=V.target;U.removeEventListener("dispose",N),C(U)}function I(V){let U=n.get(V);if(U.__webglInit===void 0)return;let Q=V.source,dt=m.get(Q);if(dt){let yt=dt[U.__cacheKey];yt.usedTimes--,yt.usedTimes===0&&P(V),Object.keys(dt).length===0&&m.delete(Q)}n.remove(V)}function P(V){let U=n.get(V);i.deleteTexture(U.__webglTexture);let Q=V.source,dt=m.get(Q);delete dt[U.__cacheKey],a.memory.textures--}function C(V){let U=n.get(V);if(V.depthTexture&&(V.depthTexture.dispose(),n.remove(V.depthTexture)),V.isWebGLCubeRenderTarget)for(let dt=0;dt<6;dt++){if(Array.isArray(U.__webglFramebuffer[dt]))for(let yt=0;yt<U.__webglFramebuffer[dt].length;yt++)i.deleteFramebuffer(U.__webglFramebuffer[dt][yt]);else i.deleteFramebuffer(U.__webglFramebuffer[dt]);U.__webglDepthbuffer&&i.deleteRenderbuffer(U.__webglDepthbuffer[dt])}else{if(Array.isArray(U.__webglFramebuffer))for(let dt=0;dt<U.__webglFramebuffer.length;dt++)i.deleteFramebuffer(U.__webglFramebuffer[dt]);else i.deleteFramebuffer(U.__webglFramebuffer);if(U.__webglDepthbuffer&&i.deleteRenderbuffer(U.__webglDepthbuffer),U.__webglMultisampledFramebuffer&&i.deleteFramebuffer(U.__webglMultisampledFramebuffer),U.__webglColorRenderbuffer)for(let dt=0;dt<U.__webglColorRenderbuffer.length;dt++)U.__webglColorRenderbuffer[dt]&&i.deleteRenderbuffer(U.__webglColorRenderbuffer[dt]);U.__webglDepthRenderbuffer&&i.deleteRenderbuffer(U.__webglDepthRenderbuffer)}let Q=V.textures;for(let dt=0,yt=Q.length;dt<yt;dt++){let st=n.get(Q[dt]);st.__webglTexture&&(i.deleteTexture(st.__webglTexture),a.memory.textures--),n.remove(Q[dt])}n.remove(V)}let z=0;function L(){z=0}function X(){let V=z;return V>=r.maxTextures&&console.warn("THREE.WebGLTextures: Trying to use "+V+" texture units while this GPU supports only "+r.maxTextures),z+=1,V}function B(V){let U=[];return U.push(V.wrapS),U.push(V.wrapT),U.push(V.wrapR||0),U.push(V.magFilter),U.push(V.minFilter),U.push(V.anisotropy),U.push(V.internalFormat),U.push(V.format),U.push(V.type),U.push(V.generateMipmaps),U.push(V.premultiplyAlpha),U.push(V.flipY),U.push(V.unpackAlignment),U.push(V.colorSpace),U.join()}function q(V,U){let Q=n.get(V);if(V.isVideoTexture&&Dt(V),V.isRenderTargetTexture===!1&&V.isExternalTexture!==!0&&V.version>0&&Q.__version!==V.version){let dt=V.image;if(dt===null)console.warn("THREE.WebGLRenderer: Texture marked for update but no image data found.");else if(dt.complete===!1)console.warn("THREE.WebGLRenderer: Texture marked for update but image is incomplete");else{at(Q,V,U);return}}else V.isExternalTexture&&(Q.__webglTexture=V.sourceTexture?V.sourceTexture:null);e.bindTexture(i.TEXTURE_2D,Q.__webglTexture,i.TEXTURE0+U)}function W(V,U){let Q=n.get(V);if(V.isRenderTargetTexture===!1&&V.version>0&&Q.__version!==V.version){at(Q,V,U);return}e.bindTexture(i.TEXTURE_2D_ARRAY,Q.__webglTexture,i.TEXTURE0+U)}function $(V,U){let Q=n.get(V);if(V.isRenderTargetTexture===!1&&V.version>0&&Q.__version!==V.version){at(Q,V,U);return}e.bindTexture(i.TEXTURE_3D,Q.__webglTexture,i.TEXTURE0+U)}function G(V,U){let Q=n.get(V);if(V.version>0&&Q.__version!==V.version){ot(Q,V,U);return}e.bindTexture(i.TEXTURE_CUBE_MAP,Q.__webglTexture,i.TEXTURE0+U)}let j={[Tr]:i.REPEAT,[wr]:i.CLAMP_TO_EDGE,[Wc]:i.MIRRORED_REPEAT},nt={[Un]:i.NEAREST,[Rm]:i.NEAREST_MIPMAP_NEAREST,[ya]:i.NEAREST_MIPMAP_LINEAR,[Tn]:i.LINEAR,[Sl]:i.LINEAR_MIPMAP_NEAREST,[oi]:i.LINEAR_MIPMAP_LINEAR},_t={[Fm]:i.NEVER,[Bm]:i.ALWAYS,[Lm]:i.LESS,[ff]:i.LEQUAL,[Um]:i.EQUAL,[km]:i.GEQUAL,[Nm]:i.GREATER,[Om]:i.NOTEQUAL};function Ft(V,U){if(U.type===Ci&&t.has("OES_texture_float_linear")===!1&&(U.magFilter===Tn||U.magFilter===Sl||U.magFilter===ya||U.magFilter===oi||U.minFilter===Tn||U.minFilter===Sl||U.minFilter===ya||U.minFilter===oi)&&console.warn("THREE.WebGLRenderer: Unable to use linear filtering with floating point textures. OES_texture_float_linear not supported on this device."),i.texParameteri(V,i.TEXTURE_WRAP_S,j[U.wrapS]),i.texParameteri(V,i.TEXTURE_WRAP_T,j[U.wrapT]),(V===i.TEXTURE_3D||V===i.TEXTURE_2D_ARRAY)&&i.texParameteri(V,i.TEXTURE_WRAP_R,j[U.wrapR]),i.texParameteri(V,i.TEXTURE_MAG_FILTER,nt[U.magFilter]),i.texParameteri(V,i.TEXTURE_MIN_FILTER,nt[U.minFilter]),U.compareFunction&&(i.texParameteri(V,i.TEXTURE_COMPARE_MODE,i.COMPARE_REF_TO_TEXTURE),i.texParameteri(V,i.TEXTURE_COMPARE_FUNC,_t[U.compareFunction])),t.has("EXT_texture_filter_anisotropic")===!0){if(U.magFilter===Un||U.minFilter!==ya&&U.minFilter!==oi||U.type===Ci&&t.has("OES_texture_float_linear")===!1)return;if(U.anisotropy>1||n.get(U).__currentAnisotropy){let Q=t.get("EXT_texture_filter_anisotropic");i.texParameterf(V,Q.TEXTURE_MAX_ANISOTROPY_EXT,Math.min(U.anisotropy,r.getMaxAnisotropy())),n.get(U).__currentAnisotropy=U.anisotropy}}}function Ht(V,U){let Q=!1;V.__webglInit===void 0&&(V.__webglInit=!0,U.addEventListener("dispose",R));let dt=U.source,yt=m.get(dt);yt===void 0&&(yt={},m.set(dt,yt));let st=B(U);if(st!==V.__cacheKey){yt[st]===void 0&&(yt[st]={texture:i.createTexture(),usedTimes:0},a.memory.textures++,Q=!0),yt[st].usedTimes++;let Bt=yt[V.__cacheKey];Bt!==void 0&&(yt[V.__cacheKey].usedTimes--,Bt.usedTimes===0&&P(U)),V.__cacheKey=st,V.__webglTexture=yt[st].texture}return Q}function Kt(V,U,Q){return Math.floor(Math.floor(V/Q)/U)}function ee(V,U,Q,dt){let st=V.updateRanges;if(st.length===0)e.texSubImage2D(i.TEXTURE_2D,0,0,0,U.width,U.height,Q,dt,U.data);else{st.sort((Mt,Nt)=>Mt.start-Nt.start);let Bt=0;for(let Mt=1;Mt<st.length;Mt++){let Nt=st[Bt],le=st[Mt],Qt=Nt.start+Nt.count,Ot=Kt(le.start,U.width,4),pe=Kt(Nt.start,U.width,4);le.start<=Qt+1&&Ot===pe&&Kt(le.start+le.count-1,U.width,4)===Ot?Nt.count=Math.max(Nt.count,le.start+le.count-Nt.start):(++Bt,st[Bt]=le)}st.length=Bt+1;let Ct=i.getParameter(i.UNPACK_ROW_LENGTH),jt=i.getParameter(i.UNPACK_SKIP_PIXELS),Jt=i.getParameter(i.UNPACK_SKIP_ROWS);i.pixelStorei(i.UNPACK_ROW_LENGTH,U.width);for(let Mt=0,Nt=st.length;Mt<Nt;Mt++){let le=st[Mt],Qt=Math.floor(le.start/4),Ot=Math.ceil(le.count/4),pe=Qt%U.width,Z=Math.floor(Qt/U.width),Rt=Ot,Lt=1;i.pixelStorei(i.UNPACK_SKIP_PIXELS,pe),i.pixelStorei(i.UNPACK_SKIP_ROWS,Z),e.texSubImage2D(i.TEXTURE_2D,0,pe,Z,Rt,Lt,Q,dt,U.data)}V.clearUpdateRanges(),i.pixelStorei(i.UNPACK_ROW_LENGTH,Ct),i.pixelStorei(i.UNPACK_SKIP_PIXELS,jt),i.pixelStorei(i.UNPACK_SKIP_ROWS,Jt)}}function at(V,U,Q){let dt=i.TEXTURE_2D;(U.isDataArrayTexture||U.isCompressedArrayTexture)&&(dt=i.TEXTURE_2D_ARRAY),U.isData3DTexture&&(dt=i.TEXTURE_3D);let yt=Ht(V,U),st=U.source;e.bindTexture(dt,V.__webglTexture,i.TEXTURE0+Q);let Bt=n.get(st);if(st.version!==Bt.__version||yt===!0){e.activeTexture(i.TEXTURE0+Q);let Ct=Te.getPrimaries(Te.workingColorSpace),jt=U.colorSpace===ur?null:Te.getPrimaries(U.colorSpace),Jt=U.colorSpace===ur||Ct===jt?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,U.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,U.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,U.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,Jt);let Mt=b(U.image,!1,r.maxTextureSize);Mt=fe(U,Mt);let Nt=s.convert(U.format,U.colorSpace),le=s.convert(U.type),Qt=w(U.internalFormat,Nt,le,U.colorSpace,U.isVideoTexture);Ft(dt,U);let Ot,pe=U.mipmaps,Z=U.isVideoTexture!==!0,Rt=Bt.__version===void 0||yt===!0,Lt=st.dataReady,Xt=A(U,Mt);if(U.isDepthTexture)Qt=S(U.format===so,U.type),Rt&&(Z?e.texStorage2D(i.TEXTURE_2D,1,Qt,Mt.width,Mt.height):e.texImage2D(i.TEXTURE_2D,0,Qt,Mt.width,Mt.height,0,Nt,le,null));else if(U.isDataTexture)if(pe.length>0){Z&&Rt&&e.texStorage2D(i.TEXTURE_2D,Xt,Qt,pe[0].width,pe[0].height);for(let Et=0,vt=pe.length;Et<vt;Et++)Ot=pe[Et],Z?Lt&&e.texSubImage2D(i.TEXTURE_2D,Et,0,0,Ot.width,Ot.height,Nt,le,Ot.data):e.texImage2D(i.TEXTURE_2D,Et,Qt,Ot.width,Ot.height,0,Nt,le,Ot.data);U.generateMipmaps=!1}else Z?(Rt&&e.texStorage2D(i.TEXTURE_2D,Xt,Qt,Mt.width,Mt.height),Lt&&ee(U,Mt,Nt,le)):e.texImage2D(i.TEXTURE_2D,0,Qt,Mt.width,Mt.height,0,Nt,le,Mt.data);else if(U.isCompressedTexture)if(U.isCompressedArrayTexture){Z&&Rt&&e.texStorage3D(i.TEXTURE_2D_ARRAY,Xt,Qt,pe[0].width,pe[0].height,Mt.depth);for(let Et=0,vt=pe.length;Et<vt;Et++)if(Ot=pe[Et],U.format!==xn)if(Nt!==null)if(Z){if(Lt)if(U.layerUpdates.size>0){let Wt=vf(Ot.width,Ot.height,U.format,U.type);for(let ct of U.layerUpdates){let pt=Ot.data.subarray(ct*Wt/Ot.data.BYTES_PER_ELEMENT,(ct+1)*Wt/Ot.data.BYTES_PER_ELEMENT);e.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,Et,0,0,ct,Ot.width,Ot.height,1,Nt,pt)}U.clearLayerUpdates()}else e.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,Et,0,0,0,Ot.width,Ot.height,Mt.depth,Nt,Ot.data)}else e.compressedTexImage3D(i.TEXTURE_2D_ARRAY,Et,Qt,Ot.width,Ot.height,Mt.depth,0,Ot.data,0,0);else console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()");else Z?Lt&&e.texSubImage3D(i.TEXTURE_2D_ARRAY,Et,0,0,0,Ot.width,Ot.height,Mt.depth,Nt,le,Ot.data):e.texImage3D(i.TEXTURE_2D_ARRAY,Et,Qt,Ot.width,Ot.height,Mt.depth,0,Nt,le,Ot.data)}else{Z&&Rt&&e.texStorage2D(i.TEXTURE_2D,Xt,Qt,pe[0].width,pe[0].height);for(let Et=0,vt=pe.length;Et<vt;Et++)Ot=pe[Et],U.format!==xn?Nt!==null?Z?Lt&&e.compressedTexSubImage2D(i.TEXTURE_2D,Et,0,0,Ot.width,Ot.height,Nt,Ot.data):e.compressedTexImage2D(i.TEXTURE_2D,Et,Qt,Ot.width,Ot.height,0,Ot.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()"):Z?Lt&&e.texSubImage2D(i.TEXTURE_2D,Et,0,0,Ot.width,Ot.height,Nt,le,Ot.data):e.texImage2D(i.TEXTURE_2D,Et,Qt,Ot.width,Ot.height,0,Nt,le,Ot.data)}else if(U.isDataArrayTexture)if(Z){if(Rt&&e.texStorage3D(i.TEXTURE_2D_ARRAY,Xt,Qt,Mt.width,Mt.height,Mt.depth),Lt)if(U.layerUpdates.size>0){let Et=vf(Mt.width,Mt.height,U.format,U.type);for(let vt of U.layerUpdates){let Wt=Mt.data.subarray(vt*Et/Mt.data.BYTES_PER_ELEMENT,(vt+1)*Et/Mt.data.BYTES_PER_ELEMENT);e.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,vt,Mt.width,Mt.height,1,Nt,le,Wt)}U.clearLayerUpdates()}else e.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,0,Mt.width,Mt.height,Mt.depth,Nt,le,Mt.data)}else e.texImage3D(i.TEXTURE_2D_ARRAY,0,Qt,Mt.width,Mt.height,Mt.depth,0,Nt,le,Mt.data);else if(U.isData3DTexture)Z?(Rt&&e.texStorage3D(i.TEXTURE_3D,Xt,Qt,Mt.width,Mt.height,Mt.depth),Lt&&e.texSubImage3D(i.TEXTURE_3D,0,0,0,0,Mt.width,Mt.height,Mt.depth,Nt,le,Mt.data)):e.texImage3D(i.TEXTURE_3D,0,Qt,Mt.width,Mt.height,Mt.depth,0,Nt,le,Mt.data);else if(U.isFramebufferTexture){if(Rt)if(Z)e.texStorage2D(i.TEXTURE_2D,Xt,Qt,Mt.width,Mt.height);else{let Et=Mt.width,vt=Mt.height;for(let Wt=0;Wt<Xt;Wt++)e.texImage2D(i.TEXTURE_2D,Wt,Qt,Et,vt,0,Nt,le,null),Et>>=1,vt>>=1}}else if(pe.length>0){if(Z&&Rt){let Et=ne(pe[0]);e.texStorage2D(i.TEXTURE_2D,Xt,Qt,Et.width,Et.height)}for(let Et=0,vt=pe.length;Et<vt;Et++)Ot=pe[Et],Z?Lt&&e.texSubImage2D(i.TEXTURE_2D,Et,0,0,Nt,le,Ot):e.texImage2D(i.TEXTURE_2D,Et,Qt,Nt,le,Ot);U.generateMipmaps=!1}else if(Z){if(Rt){let Et=ne(Mt);e.texStorage2D(i.TEXTURE_2D,Xt,Qt,Et.width,Et.height)}Lt&&e.texSubImage2D(i.TEXTURE_2D,0,0,0,Nt,le,Mt)}else e.texImage2D(i.TEXTURE_2D,0,Qt,Nt,le,Mt);y(U)&&_(dt),Bt.__version=st.version,U.onUpdate&&U.onUpdate(U)}V.__version=U.version}function ot(V,U,Q){if(U.image.length!==6)return;let dt=Ht(V,U),yt=U.source;e.bindTexture(i.TEXTURE_CUBE_MAP,V.__webglTexture,i.TEXTURE0+Q);let st=n.get(yt);if(yt.version!==st.__version||dt===!0){e.activeTexture(i.TEXTURE0+Q);let Bt=Te.getPrimaries(Te.workingColorSpace),Ct=U.colorSpace===ur?null:Te.getPrimaries(U.colorSpace),jt=U.colorSpace===ur||Bt===Ct?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,U.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,U.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,U.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,jt);let Jt=U.isCompressedTexture||U.image[0].isCompressedTexture,Mt=U.image[0]&&U.image[0].isDataTexture,Nt=[];for(let vt=0;vt<6;vt++)!Jt&&!Mt?Nt[vt]=b(U.image[vt],!0,r.maxCubemapSize):Nt[vt]=Mt?U.image[vt].image:U.image[vt],Nt[vt]=fe(U,Nt[vt]);let le=Nt[0],Qt=s.convert(U.format,U.colorSpace),Ot=s.convert(U.type),pe=w(U.internalFormat,Qt,Ot,U.colorSpace),Z=U.isVideoTexture!==!0,Rt=st.__version===void 0||dt===!0,Lt=yt.dataReady,Xt=A(U,le);Ft(i.TEXTURE_CUBE_MAP,U);let Et;if(Jt){Z&&Rt&&e.texStorage2D(i.TEXTURE_CUBE_MAP,Xt,pe,le.width,le.height);for(let vt=0;vt<6;vt++){Et=Nt[vt].mipmaps;for(let Wt=0;Wt<Et.length;Wt++){let ct=Et[Wt];U.format!==xn?Qt!==null?Z?Lt&&e.compressedTexSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt,0,0,ct.width,ct.height,Qt,ct.data):e.compressedTexImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt,pe,ct.width,ct.height,0,ct.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .setTextureCube()"):Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt,0,0,ct.width,ct.height,Qt,Ot,ct.data):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt,pe,ct.width,ct.height,0,Qt,Ot,ct.data)}}}else{if(Et=U.mipmaps,Z&&Rt){Et.length>0&&Xt++;let vt=ne(Nt[0]);e.texStorage2D(i.TEXTURE_CUBE_MAP,Xt,pe,vt.width,vt.height)}for(let vt=0;vt<6;vt++)if(Mt){Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,0,0,0,Nt[vt].width,Nt[vt].height,Qt,Ot,Nt[vt].data):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,0,pe,Nt[vt].width,Nt[vt].height,0,Qt,Ot,Nt[vt].data);for(let Wt=0;Wt<Et.length;Wt++){let pt=Et[Wt].image[vt].image;Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt+1,0,0,pt.width,pt.height,Qt,Ot,pt.data):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt+1,pe,pt.width,pt.height,0,Qt,Ot,pt.data)}}else{Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,0,0,0,Qt,Ot,Nt[vt]):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,0,pe,Qt,Ot,Nt[vt]);for(let Wt=0;Wt<Et.length;Wt++){let ct=Et[Wt];Z?Lt&&e.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt+1,0,0,Qt,Ot,ct.image[vt]):e.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+vt,Wt+1,pe,Qt,Ot,ct.image[vt])}}}y(U)&&_(i.TEXTURE_CUBE_MAP),st.__version=yt.version,U.onUpdate&&U.onUpdate(U)}V.__version=U.version}function xt(V,U,Q,dt,yt,st){let Bt=s.convert(Q.format,Q.colorSpace),Ct=s.convert(Q.type),jt=w(Q.internalFormat,Bt,Ct,Q.colorSpace),Jt=n.get(U),Mt=n.get(Q);if(Mt.__renderTarget=U,!Jt.__hasExternalTextures){let Nt=Math.max(1,U.width>>st),le=Math.max(1,U.height>>st);yt===i.TEXTURE_3D||yt===i.TEXTURE_2D_ARRAY?e.texImage3D(yt,st,jt,Nt,le,U.depth,0,Bt,Ct,null):e.texImage2D(yt,st,jt,Nt,le,0,Bt,Ct,null)}e.bindFramebuffer(i.FRAMEBUFFER,V),ht(U)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,dt,yt,Mt.__webglTexture,0,Ae(U)):(yt===i.TEXTURE_2D||yt>=i.TEXTURE_CUBE_MAP_POSITIVE_X&&yt<=i.TEXTURE_CUBE_MAP_NEGATIVE_Z)&&i.framebufferTexture2D(i.FRAMEBUFFER,dt,yt,Mt.__webglTexture,st),e.bindFramebuffer(i.FRAMEBUFFER,null)}function It(V,U,Q){if(i.bindRenderbuffer(i.RENDERBUFFER,V),U.depthBuffer){let dt=U.depthTexture,yt=dt&&dt.isDepthTexture?dt.type:null,st=S(U.stencilBuffer,yt),Bt=U.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,Ct=Ae(U);ht(U)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Ct,st,U.width,U.height):Q?i.renderbufferStorageMultisample(i.RENDERBUFFER,Ct,st,U.width,U.height):i.renderbufferStorage(i.RENDERBUFFER,st,U.width,U.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,Bt,i.RENDERBUFFER,V)}else{let dt=U.textures;for(let yt=0;yt<dt.length;yt++){let st=dt[yt],Bt=s.convert(st.format,st.colorSpace),Ct=s.convert(st.type),jt=w(st.internalFormat,Bt,Ct,st.colorSpace),Jt=Ae(U);Q&&ht(U)===!1?i.renderbufferStorageMultisample(i.RENDERBUFFER,Jt,jt,U.width,U.height):ht(U)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Jt,jt,U.width,U.height):i.renderbufferStorage(i.RENDERBUFFER,jt,U.width,U.height)}}i.bindRenderbuffer(i.RENDERBUFFER,null)}function At(V,U){if(U&&U.isWebGLCubeRenderTarget)throw new Error("Depth Texture with cube render targets is not supported");if(e.bindFramebuffer(i.FRAMEBUFFER,V),!(U.depthTexture&&U.depthTexture.isDepthTexture))throw new Error("renderTarget.depthTexture must be an instance of THREE.DepthTexture");let dt=n.get(U.depthTexture);dt.__renderTarget=U,(!dt.__webglTexture||U.depthTexture.image.width!==U.width||U.depthTexture.image.height!==U.height)&&(U.depthTexture.image.width=U.width,U.depthTexture.image.height=U.height,U.depthTexture.needsUpdate=!0),q(U.depthTexture,0);let yt=dt.__webglTexture,st=Ae(U);if(U.depthTexture.format===Zs)ht(U)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,yt,0,st):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,yt,0);else if(U.depthTexture.format===so)ht(U)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,yt,0,st):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,yt,0);else throw new Error("Unknown depthTexture format")}function ft(V){let U=n.get(V),Q=V.isWebGLCubeRenderTarget===!0;if(U.__boundDepthTexture!==V.depthTexture){let dt=V.depthTexture;if(U.__depthDisposeCallback&&U.__depthDisposeCallback(),dt){let yt=()=>{delete U.__boundDepthTexture,delete U.__depthDisposeCallback,dt.removeEventListener("dispose",yt)};dt.addEventListener("dispose",yt),U.__depthDisposeCallback=yt}U.__boundDepthTexture=dt}if(V.depthTexture&&!U.__autoAllocateDepthBuffer){if(Q)throw new Error("target.depthTexture not supported in Cube render targets");let dt=V.texture.mipmaps;dt&&dt.length>0?At(U.__webglFramebuffer[0],V):At(U.__webglFramebuffer,V)}else if(Q){U.__webglDepthbuffer=[];for(let dt=0;dt<6;dt++)if(e.bindFramebuffer(i.FRAMEBUFFER,U.__webglFramebuffer[dt]),U.__webglDepthbuffer[dt]===void 0)U.__webglDepthbuffer[dt]=i.createRenderbuffer(),It(U.__webglDepthbuffer[dt],V,!1);else{let yt=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,st=U.__webglDepthbuffer[dt];i.bindRenderbuffer(i.RENDERBUFFER,st),i.framebufferRenderbuffer(i.FRAMEBUFFER,yt,i.RENDERBUFFER,st)}}else{let dt=V.texture.mipmaps;if(dt&&dt.length>0?e.bindFramebuffer(i.FRAMEBUFFER,U.__webglFramebuffer[0]):e.bindFramebuffer(i.FRAMEBUFFER,U.__webglFramebuffer),U.__webglDepthbuffer===void 0)U.__webglDepthbuffer=i.createRenderbuffer(),It(U.__webglDepthbuffer,V,!1);else{let yt=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,st=U.__webglDepthbuffer;i.bindRenderbuffer(i.RENDERBUFFER,st),i.framebufferRenderbuffer(i.FRAMEBUFFER,yt,i.RENDERBUFFER,st)}}e.bindFramebuffer(i.FRAMEBUFFER,null)}function Pt(V,U,Q){let dt=n.get(V);U!==void 0&&xt(dt.__webglFramebuffer,V,V.texture,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,0),Q!==void 0&&ft(V)}function Y(V){let U=V.texture,Q=n.get(V),dt=n.get(U);V.addEventListener("dispose",N);let yt=V.textures,st=V.isWebGLCubeRenderTarget===!0,Bt=yt.length>1;if(Bt||(dt.__webglTexture===void 0&&(dt.__webglTexture=i.createTexture()),dt.__version=U.version,a.memory.textures++),st){Q.__webglFramebuffer=[];for(let Ct=0;Ct<6;Ct++)if(U.mipmaps&&U.mipmaps.length>0){Q.__webglFramebuffer[Ct]=[];for(let jt=0;jt<U.mipmaps.length;jt++)Q.__webglFramebuffer[Ct][jt]=i.createFramebuffer()}else Q.__webglFramebuffer[Ct]=i.createFramebuffer()}else{if(U.mipmaps&&U.mipmaps.length>0){Q.__webglFramebuffer=[];for(let Ct=0;Ct<U.mipmaps.length;Ct++)Q.__webglFramebuffer[Ct]=i.createFramebuffer()}else Q.__webglFramebuffer=i.createFramebuffer();if(Bt)for(let Ct=0,jt=yt.length;Ct<jt;Ct++){let Jt=n.get(yt[Ct]);Jt.__webglTexture===void 0&&(Jt.__webglTexture=i.createTexture(),a.memory.textures++)}if(V.samples>0&&ht(V)===!1){Q.__webglMultisampledFramebuffer=i.createFramebuffer(),Q.__webglColorRenderbuffer=[],e.bindFramebuffer(i.FRAMEBUFFER,Q.__webglMultisampledFramebuffer);for(let Ct=0;Ct<yt.length;Ct++){let jt=yt[Ct];Q.__webglColorRenderbuffer[Ct]=i.createRenderbuffer(),i.bindRenderbuffer(i.RENDERBUFFER,Q.__webglColorRenderbuffer[Ct]);let Jt=s.convert(jt.format,jt.colorSpace),Mt=s.convert(jt.type),Nt=w(jt.internalFormat,Jt,Mt,jt.colorSpace,V.isXRRenderTarget===!0),le=Ae(V);i.renderbufferStorageMultisample(i.RENDERBUFFER,le,Nt,V.width,V.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ct,i.RENDERBUFFER,Q.__webglColorRenderbuffer[Ct])}i.bindRenderbuffer(i.RENDERBUFFER,null),V.depthBuffer&&(Q.__webglDepthRenderbuffer=i.createRenderbuffer(),It(Q.__webglDepthRenderbuffer,V,!0)),e.bindFramebuffer(i.FRAMEBUFFER,null)}}if(st){e.bindTexture(i.TEXTURE_CUBE_MAP,dt.__webglTexture),Ft(i.TEXTURE_CUBE_MAP,U);for(let Ct=0;Ct<6;Ct++)if(U.mipmaps&&U.mipmaps.length>0)for(let jt=0;jt<U.mipmaps.length;jt++)xt(Q.__webglFramebuffer[Ct][jt],V,U,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Ct,jt);else xt(Q.__webglFramebuffer[Ct],V,U,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Ct,0);y(U)&&_(i.TEXTURE_CUBE_MAP),e.unbindTexture()}else if(Bt){for(let Ct=0,jt=yt.length;Ct<jt;Ct++){let Jt=yt[Ct],Mt=n.get(Jt),Nt=i.TEXTURE_2D;(V.isWebGL3DRenderTarget||V.isWebGLArrayRenderTarget)&&(Nt=V.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),e.bindTexture(Nt,Mt.__webglTexture),Ft(Nt,Jt),xt(Q.__webglFramebuffer,V,Jt,i.COLOR_ATTACHMENT0+Ct,Nt,0),y(Jt)&&_(Nt)}e.unbindTexture()}else{let Ct=i.TEXTURE_2D;if((V.isWebGL3DRenderTarget||V.isWebGLArrayRenderTarget)&&(Ct=V.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),e.bindTexture(Ct,dt.__webglTexture),Ft(Ct,U),U.mipmaps&&U.mipmaps.length>0)for(let jt=0;jt<U.mipmaps.length;jt++)xt(Q.__webglFramebuffer[jt],V,U,i.COLOR_ATTACHMENT0,Ct,jt);else xt(Q.__webglFramebuffer,V,U,i.COLOR_ATTACHMENT0,Ct,0);y(U)&&_(Ct),e.unbindTexture()}V.depthBuffer&&ft(V)}function he(V){let U=V.textures;for(let Q=0,dt=U.length;Q<dt;Q++){let yt=U[Q];if(y(yt)){let st=E(V),Bt=n.get(yt).__webglTexture;e.bindTexture(st,Bt),_(st),e.unbindTexture()}}}let Gt=[],Zt=[];function Vt(V){if(V.samples>0){if(ht(V)===!1){let U=V.textures,Q=V.width,dt=V.height,yt=i.COLOR_BUFFER_BIT,st=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,Bt=n.get(V),Ct=U.length>1;if(Ct)for(let Jt=0;Jt<U.length;Jt++)e.bindFramebuffer(i.FRAMEBUFFER,Bt.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Jt,i.RENDERBUFFER,null),e.bindFramebuffer(i.FRAMEBUFFER,Bt.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Jt,i.TEXTURE_2D,null,0);e.bindFramebuffer(i.READ_FRAMEBUFFER,Bt.__webglMultisampledFramebuffer);let jt=V.texture.mipmaps;jt&&jt.length>0?e.bindFramebuffer(i.DRAW_FRAMEBUFFER,Bt.__webglFramebuffer[0]):e.bindFramebuffer(i.DRAW_FRAMEBUFFER,Bt.__webglFramebuffer);for(let Jt=0;Jt<U.length;Jt++){if(V.resolveDepthBuffer&&(V.depthBuffer&&(yt|=i.DEPTH_BUFFER_BIT),V.stencilBuffer&&V.resolveStencilBuffer&&(yt|=i.STENCIL_BUFFER_BIT)),Ct){i.framebufferRenderbuffer(i.READ_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.RENDERBUFFER,Bt.__webglColorRenderbuffer[Jt]);let Mt=n.get(U[Jt]).__webglTexture;i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,Mt,0)}i.blitFramebuffer(0,0,Q,dt,0,0,Q,dt,yt,i.NEAREST),u===!0&&(Gt.length=0,Zt.length=0,Gt.push(i.COLOR_ATTACHMENT0+Jt),V.depthBuffer&&V.resolveDepthBuffer===!1&&(Gt.push(st),Zt.push(st),i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,Zt)),i.invalidateFramebuffer(i.READ_FRAMEBUFFER,Gt))}if(e.bindFramebuffer(i.READ_FRAMEBUFFER,null),e.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),Ct)for(let Jt=0;Jt<U.length;Jt++){e.bindFramebuffer(i.FRAMEBUFFER,Bt.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Jt,i.RENDERBUFFER,Bt.__webglColorRenderbuffer[Jt]);let Mt=n.get(U[Jt]).__webglTexture;e.bindFramebuffer(i.FRAMEBUFFER,Bt.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Jt,i.TEXTURE_2D,Mt,0)}e.bindFramebuffer(i.DRAW_FRAMEBUFFER,Bt.__webglMultisampledFramebuffer)}else if(V.depthBuffer&&V.resolveDepthBuffer===!1&&u){let U=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT;i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,[U])}}}function Ae(V){return Math.min(r.maxSamples,V.samples)}function ht(V){let U=n.get(V);return V.samples>0&&t.has("WEBGL_multisampled_render_to_texture")===!0&&U.__useRenderToTexture!==!1}function Dt(V){let U=a.render.frame;d.get(V)!==U&&(d.set(V,U),V.update())}function fe(V,U){let Q=V.colorSpace,dt=V.format,yt=V.type;return V.isCompressedTexture===!0||V.isVideoTexture===!0||Q!==cs&&Q!==ur&&(Te.getTransfer(Q)===Fe?(dt!==xn||yt!==Ai)&&console.warn("THREE.WebGLTextures: sRGB encoded textures have to use RGBAFormat and UnsignedByteType."):console.error("THREE.WebGLTextures: Unsupported texture color space:",Q)),U}function ne(V){return typeof HTMLImageElement<"u"&&V instanceof HTMLImageElement?(h.width=V.naturalWidth||V.width,h.height=V.naturalHeight||V.height):typeof VideoFrame<"u"&&V instanceof VideoFrame?(h.width=V.displayWidth,h.height=V.displayHeight):(h.width=V.width,h.height=V.height),h}this.allocateTextureUnit=X,this.resetTextureUnits=L,this.setTexture2D=q,this.setTexture2DArray=W,this.setTexture3D=$,this.setTextureCube=G,this.rebindTextures=Pt,this.setupRenderTarget=Y,this.updateRenderTargetMipmap=he,this.updateMultisampleRenderTarget=Vt,this.setupDepthRenderbuffer=ft,this.setupFrameBufferTexture=xt,this.useMultisampledRTT=ht}function cE(i,t){function e(n,r=ur){let s,a=Te.getTransfer(r);if(n===Ai)return i.UNSIGNED_BYTE;if(n===wl)return i.UNSIGNED_SHORT_4_4_4_4;if(n===El)return i.UNSIGNED_SHORT_5_5_5_1;if(n===af)return i.UNSIGNED_INT_5_9_9_9_REV;if(n===cf)return i.UNSIGNED_INT_10F_11F_11F_REV;if(n===sf)return i.BYTE;if(n===of)return i.SHORT;if(n===no)return i.UNSIGNED_SHORT;if(n===Ml)return i.INT;if(n===Ir)return i.UNSIGNED_INT;if(n===Ci)return i.FLOAT;if(n===io)return i.HALF_FLOAT;if(n===lf)return i.ALPHA;if(n===hf)return i.RGB;if(n===xn)return i.RGBA;if(n===Zs)return i.DEPTH_COMPONENT;if(n===so)return i.DEPTH_STENCIL;if(n===Tl)return i.RED;if(n===Al)return i.RED_INTEGER;if(n===uf)return i.RG;if(n===Cl)return i.RG_INTEGER;if(n===Rl)return i.RGBA_INTEGER;if(n===xa||n===ba||n===Sa||n===Ma)if(a===Fe)if(s=t.get("WEBGL_compressed_texture_s3tc_srgb"),s!==null){if(n===xa)return s.COMPRESSED_SRGB_S3TC_DXT1_EXT;if(n===ba)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT;if(n===Sa)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT;if(n===Ma)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT}else return null;else if(s=t.get("WEBGL_compressed_texture_s3tc"),s!==null){if(n===xa)return s.COMPRESSED_RGB_S3TC_DXT1_EXT;if(n===ba)return s.COMPRESSED_RGBA_S3TC_DXT1_EXT;if(n===Sa)return s.COMPRESSED_RGBA_S3TC_DXT3_EXT;if(n===Ma)return s.COMPRESSED_RGBA_S3TC_DXT5_EXT}else return null;if(n===Pl||n===Il||n===Dl||n===Fl)if(s=t.get("WEBGL_compressed_texture_pvrtc"),s!==null){if(n===Pl)return s.COMPRESSED_RGB_PVRTC_4BPPV1_IMG;if(n===Il)return s.COMPRESSED_RGB_PVRTC_2BPPV1_IMG;if(n===Dl)return s.COMPRESSED_RGBA_PVRTC_4BPPV1_IMG;if(n===Fl)return s.COMPRESSED_RGBA_PVRTC_2BPPV1_IMG}else return null;if(n===Ll||n===Ul||n===Nl)if(s=t.get("WEBGL_compressed_texture_etc"),s!==null){if(n===Ll||n===Ul)return a===Fe?s.COMPRESSED_SRGB8_ETC2:s.COMPRESSED_RGB8_ETC2;if(n===Nl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ETC2_EAC:s.COMPRESSED_RGBA8_ETC2_EAC}else return null;if(n===Ol||n===kl||n===Bl||n===zl||n===Vl||n===Hl||n===Gl||n===Wl||n===Xl||n===ql||n===$l||n===Yl||n===jl||n===Zl)if(s=t.get("WEBGL_compressed_texture_astc"),s!==null){if(n===Ol)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_4x4_KHR:s.COMPRESSED_RGBA_ASTC_4x4_KHR;if(n===kl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_5x4_KHR:s.COMPRESSED_RGBA_ASTC_5x4_KHR;if(n===Bl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_5x5_KHR:s.COMPRESSED_RGBA_ASTC_5x5_KHR;if(n===zl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_6x5_KHR:s.COMPRESSED_RGBA_ASTC_6x5_KHR;if(n===Vl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_6x6_KHR:s.COMPRESSED_RGBA_ASTC_6x6_KHR;if(n===Hl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x5_KHR:s.COMPRESSED_RGBA_ASTC_8x5_KHR;if(n===Gl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x6_KHR:s.COMPRESSED_RGBA_ASTC_8x6_KHR;if(n===Wl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x8_KHR:s.COMPRESSED_RGBA_ASTC_8x8_KHR;if(n===Xl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x5_KHR:s.COMPRESSED_RGBA_ASTC_10x5_KHR;if(n===ql)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x6_KHR:s.COMPRESSED_RGBA_ASTC_10x6_KHR;if(n===$l)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x8_KHR:s.COMPRESSED_RGBA_ASTC_10x8_KHR;if(n===Yl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x10_KHR:s.COMPRESSED_RGBA_ASTC_10x10_KHR;if(n===jl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_12x10_KHR:s.COMPRESSED_RGBA_ASTC_12x10_KHR;if(n===Zl)return a===Fe?s.COMPRESSED_SRGB8_ALPHA8_ASTC_12x12_KHR:s.COMPRESSED_RGBA_ASTC_12x12_KHR}else return null;if(n===Jl||n===Kl||n===Ql)if(s=t.get("EXT_texture_compression_bptc"),s!==null){if(n===Jl)return a===Fe?s.COMPRESSED_SRGB_ALPHA_BPTC_UNORM_EXT:s.COMPRESSED_RGBA_BPTC_UNORM_EXT;if(n===Kl)return s.COMPRESSED_RGB_BPTC_SIGNED_FLOAT_EXT;if(n===Ql)return s.COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT_EXT}else return null;if(n===th||n===eh||n===nh||n===ih)if(s=t.get("EXT_texture_compression_rgtc"),s!==null){if(n===th)return s.COMPRESSED_RED_RGTC1_EXT;if(n===eh)return s.COMPRESSED_SIGNED_RED_RGTC1_EXT;if(n===nh)return s.COMPRESSED_RED_GREEN_RGTC2_EXT;if(n===ih)return s.COMPRESSED_SIGNED_RED_GREEN_RGTC2_EXT}else return null;return n===ro?i.UNSIGNED_INT_24_8:i[n]!==void 0?i[n]:null}return{convert:e}}var lE=`
void main() {

	gl_Position = vec4( position, 1.0 );

}`,hE=`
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

}`,If=class{constructor(){this.texture=null,this.mesh=null,this.depthNear=0,this.depthFar=0}init(t,e){if(this.texture===null){let n=new ca(t.texture);(t.depthNear!==e.depthNear||t.depthFar!==e.depthFar)&&(this.depthNear=t.depthNear,this.depthFar=t.depthFar),this.texture=n}}getMesh(t){if(this.texture!==null&&this.mesh===null){let e=t.cameras[0].viewport,n=new Ei({vertexShader:lE,fragmentShader:hE,uniforms:{depthColor:{value:this.texture},depthWidth:{value:e.z},depthHeight:{value:e.w}}});this.mesh=new Ie(new Ti(20,20),n)}return this.mesh}reset(){this.texture=null,this.mesh=null}getDepthTexture(){return this.texture}},Df=class extends ar{constructor(t,e){super();let n=this,r=null,s=1,a=null,l="local-floor",u=1,h=null,d=null,f=null,m=null,g=null,x=null,b=typeof XRWebGLBinding<"u",y=new If,_={},E=e.getContextAttributes(),w=null,S=null,A=[],R=[],N=new ge,I=null,P=new En;P.viewport=new De;let C=new En;C.viewport=new De;let z=[P,C],L=new ul,X=null,B=null;this.cameraAutoUpdate=!0,this.enabled=!1,this.isPresenting=!1,this.getController=function(at){let ot=A[at];return ot===void 0&&(ot=new Qs,A[at]=ot),ot.getTargetRaySpace()},this.getControllerGrip=function(at){let ot=A[at];return ot===void 0&&(ot=new Qs,A[at]=ot),ot.getGripSpace()},this.getHand=function(at){let ot=A[at];return ot===void 0&&(ot=new Qs,A[at]=ot),ot.getHandSpace()};function q(at){let ot=R.indexOf(at.inputSource);if(ot===-1)return;let xt=A[ot];xt!==void 0&&(xt.update(at.inputSource,at.frame,h||a),xt.dispatchEvent({type:at.type,data:at.inputSource}))}function W(){r.removeEventListener("select",q),r.removeEventListener("selectstart",q),r.removeEventListener("selectend",q),r.removeEventListener("squeeze",q),r.removeEventListener("squeezestart",q),r.removeEventListener("squeezeend",q),r.removeEventListener("end",W),r.removeEventListener("inputsourceschange",$);for(let at=0;at<A.length;at++){let ot=R[at];ot!==null&&(R[at]=null,A[at].disconnect(ot))}X=null,B=null,y.reset();for(let at in _)delete _[at];t.setRenderTarget(w),g=null,m=null,f=null,r=null,S=null,ee.stop(),n.isPresenting=!1,t.setPixelRatio(I),t.setSize(N.width,N.height,!1),n.dispatchEvent({type:"sessionend"})}this.setFramebufferScaleFactor=function(at){s=at,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change framebuffer scale while presenting.")},this.setReferenceSpaceType=function(at){l=at,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change reference space type while presenting.")},this.getReferenceSpace=function(){return h||a},this.setReferenceSpace=function(at){h=at},this.getBaseLayer=function(){return m!==null?m:g},this.getBinding=function(){return f===null&&b&&(f=new XRWebGLBinding(r,e)),f},this.getFrame=function(){return x},this.getSession=function(){return r},this.setSession=async function(at){if(r=at,r!==null){if(w=t.getRenderTarget(),r.addEventListener("select",q),r.addEventListener("selectstart",q),r.addEventListener("selectend",q),r.addEventListener("squeeze",q),r.addEventListener("squeezestart",q),r.addEventListener("squeezeend",q),r.addEventListener("end",W),r.addEventListener("inputsourceschange",$),E.xrCompatible!==!0&&await e.makeXRCompatible(),I=t.getPixelRatio(),t.getSize(N),b&&"createProjectionLayer"in XRWebGLBinding.prototype){let xt=null,It=null,At=null;E.depth&&(At=E.stencil?e.DEPTH24_STENCIL8:e.DEPTH_COMPONENT24,xt=E.stencil?so:Zs,It=E.stencil?ro:Ir);let ft={colorFormat:e.RGBA8,depthFormat:At,scaleFactor:s};f=this.getBinding(),m=f.createProjectionLayer(ft),r.updateRenderState({layers:[m]}),t.setPixelRatio(1),t.setSize(m.textureWidth,m.textureHeight,!1),S=new Wi(m.textureWidth,m.textureHeight,{format:xn,type:Ai,depthTexture:new aa(m.textureWidth,m.textureHeight,It,void 0,void 0,void 0,void 0,void 0,void 0,xt),stencilBuffer:E.stencil,colorSpace:t.outputColorSpace,samples:E.antialias?4:0,resolveDepthBuffer:m.ignoreDepthValues===!1,resolveStencilBuffer:m.ignoreDepthValues===!1})}else{let xt={antialias:E.antialias,alpha:!0,depth:E.depth,stencil:E.stencil,framebufferScaleFactor:s};g=new XRWebGLLayer(r,e,xt),r.updateRenderState({baseLayer:g}),t.setPixelRatio(1),t.setSize(g.framebufferWidth,g.framebufferHeight,!1),S=new Wi(g.framebufferWidth,g.framebufferHeight,{format:xn,type:Ai,colorSpace:t.outputColorSpace,stencilBuffer:E.stencil,resolveDepthBuffer:g.ignoreDepthValues===!1,resolveStencilBuffer:g.ignoreDepthValues===!1})}S.isXRRenderTarget=!0,this.setFoveation(u),h=null,a=await r.requestReferenceSpace(l),ee.setContext(r),ee.start(),n.isPresenting=!0,n.dispatchEvent({type:"sessionstart"})}},this.getEnvironmentBlendMode=function(){if(r!==null)return r.environmentBlendMode},this.getDepthTexture=function(){return y.getDepthTexture()};function $(at){for(let ot=0;ot<at.removed.length;ot++){let xt=at.removed[ot],It=R.indexOf(xt);It>=0&&(R[It]=null,A[It].disconnect(xt))}for(let ot=0;ot<at.added.length;ot++){let xt=at.added[ot],It=R.indexOf(xt);if(It===-1){for(let ft=0;ft<A.length;ft++)if(ft>=R.length){R.push(xt),It=ft;break}else if(R[ft]===null){R[ft]=xt,It=ft;break}if(It===-1)break}let At=A[It];At&&At.connect(xt)}}let G=new K,j=new K;function nt(at,ot,xt){G.setFromMatrixPosition(ot.matrixWorld),j.setFromMatrixPosition(xt.matrixWorld);let It=G.distanceTo(j),At=ot.projectionMatrix.elements,ft=xt.projectionMatrix.elements,Pt=At[14]/(At[10]-1),Y=At[14]/(At[10]+1),he=(At[9]+1)/At[5],Gt=(At[9]-1)/At[5],Zt=(At[8]-1)/At[0],Vt=(ft[8]+1)/ft[0],Ae=Pt*Zt,ht=Pt*Vt,Dt=It/(-Zt+Vt),fe=Dt*-Zt;if(ot.matrixWorld.decompose(at.position,at.quaternion,at.scale),at.translateX(fe),at.translateZ(Dt),at.matrixWorld.compose(at.position,at.quaternion,at.scale),at.matrixWorldInverse.copy(at.matrixWorld).invert(),At[10]===-1)at.projectionMatrix.copy(ot.projectionMatrix),at.projectionMatrixInverse.copy(ot.projectionMatrixInverse);else{let ne=Pt+Dt,V=Y+Dt,U=Ae-fe,Q=ht+(It-fe),dt=he*Y/V*ne,yt=Gt*Y/V*ne;at.projectionMatrix.makePerspective(U,Q,dt,yt,ne,V),at.projectionMatrixInverse.copy(at.projectionMatrix).invert()}}function _t(at,ot){ot===null?at.matrixWorld.copy(at.matrix):at.matrixWorld.multiplyMatrices(ot.matrixWorld,at.matrix),at.matrixWorldInverse.copy(at.matrixWorld).invert()}this.updateCamera=function(at){if(r===null)return;let ot=at.near,xt=at.far;y.texture!==null&&(y.depthNear>0&&(ot=y.depthNear),y.depthFar>0&&(xt=y.depthFar)),L.near=C.near=P.near=ot,L.far=C.far=P.far=xt,(X!==L.near||B!==L.far)&&(r.updateRenderState({depthNear:L.near,depthFar:L.far}),X=L.near,B=L.far),L.layers.mask=at.layers.mask|6,P.layers.mask=L.layers.mask&3,C.layers.mask=L.layers.mask&5;let It=at.parent,At=L.cameras;_t(L,It);for(let ft=0;ft<At.length;ft++)_t(At[ft],It);At.length===2?nt(L,P,C):L.projectionMatrix.copy(P.projectionMatrix),Ft(at,L,It)};function Ft(at,ot,xt){xt===null?at.matrix.copy(ot.matrixWorld):(at.matrix.copy(xt.matrixWorld),at.matrix.invert(),at.matrix.multiply(ot.matrixWorld)),at.matrix.decompose(at.position,at.quaternion,at.scale),at.updateMatrixWorld(!0),at.projectionMatrix.copy(ot.projectionMatrix),at.projectionMatrixInverse.copy(ot.projectionMatrixInverse),at.isPerspectiveCamera&&(at.fov=qc*2*Math.atan(1/at.projectionMatrix.elements[5]),at.zoom=1)}this.getCamera=function(){return L},this.getFoveation=function(){if(!(m===null&&g===null))return u},this.setFoveation=function(at){u=at,m!==null&&(m.fixedFoveation=at),g!==null&&g.fixedFoveation!==void 0&&(g.fixedFoveation=at)},this.hasDepthSensing=function(){return y.texture!==null},this.getDepthSensingMesh=function(){return y.getMesh(L)},this.getCameraTexture=function(at){return _[at]};let Ht=null;function Kt(at,ot){if(d=ot.getViewerPose(h||a),x=ot,d!==null){let xt=d.views;g!==null&&(t.setRenderTargetFramebuffer(S,g.framebuffer),t.setRenderTarget(S));let It=!1;xt.length!==L.cameras.length&&(L.cameras.length=0,It=!0);for(let Y=0;Y<xt.length;Y++){let he=xt[Y],Gt=null;if(g!==null)Gt=g.getViewport(he);else{let Vt=f.getViewSubImage(m,he);Gt=Vt.viewport,Y===0&&(t.setRenderTargetTextures(S,Vt.colorTexture,Vt.depthStencilTexture),t.setRenderTarget(S))}let Zt=z[Y];Zt===void 0&&(Zt=new En,Zt.layers.enable(Y),Zt.viewport=new De,z[Y]=Zt),Zt.matrix.fromArray(he.transform.matrix),Zt.matrix.decompose(Zt.position,Zt.quaternion,Zt.scale),Zt.projectionMatrix.fromArray(he.projectionMatrix),Zt.projectionMatrixInverse.copy(Zt.projectionMatrix).invert(),Zt.viewport.set(Gt.x,Gt.y,Gt.width,Gt.height),Y===0&&(L.matrix.copy(Zt.matrix),L.matrix.decompose(L.position,L.quaternion,L.scale)),It===!0&&L.cameras.push(Zt)}let At=r.enabledFeatures;if(At&&At.includes("depth-sensing")&&r.depthUsage=="gpu-optimized"&&b){f=n.getBinding();let Y=f.getDepthInformation(xt[0]);Y&&Y.isValid&&Y.texture&&y.init(Y,r.renderState)}if(At&&At.includes("camera-access")&&b){t.state.unbindTexture(),f=n.getBinding();for(let Y=0;Y<xt.length;Y++){let he=xt[Y].camera;if(he){let Gt=_[he];Gt||(Gt=new ca,_[he]=Gt);let Zt=f.getCameraImage(he);Gt.sourceTexture=Zt}}}}for(let xt=0;xt<A.length;xt++){let It=R[xt],At=A[xt];It!==null&&At!==void 0&&At.update(It,ot,h||a)}Ht&&Ht(at,ot),ot.detectedPlanes&&n.dispatchEvent({type:"planesdetected",data:ot}),x=null}let ee=new mg;ee.setAnimationLoop(Kt),this.setAnimationLoop=function(at){Ht=at},this.dispose=function(){}}},ms=new Cn,uE=new Le;function fE(i,t){function e(y,_){y.matrixAutoUpdate===!0&&y.updateMatrix(),_.value.copy(y.matrix)}function n(y,_){_.color.getRGB(y.fogColor.value,mf(i)),_.isFog?(y.fogNear.value=_.near,y.fogFar.value=_.far):_.isFogExp2&&(y.fogDensity.value=_.density)}function r(y,_,E,w,S){_.isMeshBasicMaterial||_.isMeshLambertMaterial?s(y,_):_.isMeshToonMaterial?(s(y,_),f(y,_)):_.isMeshPhongMaterial?(s(y,_),d(y,_)):_.isMeshStandardMaterial?(s(y,_),m(y,_),_.isMeshPhysicalMaterial&&g(y,_,S)):_.isMeshMatcapMaterial?(s(y,_),x(y,_)):_.isMeshDepthMaterial?s(y,_):_.isMeshDistanceMaterial?(s(y,_),b(y,_)):_.isMeshNormalMaterial?s(y,_):_.isLineBasicMaterial?(a(y,_),_.isLineDashedMaterial&&l(y,_)):_.isPointsMaterial?u(y,_,E,w):_.isSpriteMaterial?h(y,_):_.isShadowMaterial?(y.color.value.copy(_.color),y.opacity.value=_.opacity):_.isShaderMaterial&&(_.uniformsNeedUpdate=!1)}function s(y,_){y.opacity.value=_.opacity,_.color&&y.diffuse.value.copy(_.color),_.emissive&&y.emissive.value.copy(_.emissive).multiplyScalar(_.emissiveIntensity),_.map&&(y.map.value=_.map,e(_.map,y.mapTransform)),_.alphaMap&&(y.alphaMap.value=_.alphaMap,e(_.alphaMap,y.alphaMapTransform)),_.bumpMap&&(y.bumpMap.value=_.bumpMap,e(_.bumpMap,y.bumpMapTransform),y.bumpScale.value=_.bumpScale,_.side===fn&&(y.bumpScale.value*=-1)),_.normalMap&&(y.normalMap.value=_.normalMap,e(_.normalMap,y.normalMapTransform),y.normalScale.value.copy(_.normalScale),_.side===fn&&y.normalScale.value.negate()),_.displacementMap&&(y.displacementMap.value=_.displacementMap,e(_.displacementMap,y.displacementMapTransform),y.displacementScale.value=_.displacementScale,y.displacementBias.value=_.displacementBias),_.emissiveMap&&(y.emissiveMap.value=_.emissiveMap,e(_.emissiveMap,y.emissiveMapTransform)),_.specularMap&&(y.specularMap.value=_.specularMap,e(_.specularMap,y.specularMapTransform)),_.alphaTest>0&&(y.alphaTest.value=_.alphaTest);let E=t.get(_),w=E.envMap,S=E.envMapRotation;w&&(y.envMap.value=w,ms.copy(S),ms.x*=-1,ms.y*=-1,ms.z*=-1,w.isCubeTexture&&w.isRenderTargetTexture===!1&&(ms.y*=-1,ms.z*=-1),y.envMapRotation.value.setFromMatrix4(uE.makeRotationFromEuler(ms)),y.flipEnvMap.value=w.isCubeTexture&&w.isRenderTargetTexture===!1?-1:1,y.reflectivity.value=_.reflectivity,y.ior.value=_.ior,y.refractionRatio.value=_.refractionRatio),_.lightMap&&(y.lightMap.value=_.lightMap,y.lightMapIntensity.value=_.lightMapIntensity,e(_.lightMap,y.lightMapTransform)),_.aoMap&&(y.aoMap.value=_.aoMap,y.aoMapIntensity.value=_.aoMapIntensity,e(_.aoMap,y.aoMapTransform))}function a(y,_){y.diffuse.value.copy(_.color),y.opacity.value=_.opacity,_.map&&(y.map.value=_.map,e(_.map,y.mapTransform))}function l(y,_){y.dashSize.value=_.dashSize,y.totalSize.value=_.dashSize+_.gapSize,y.scale.value=_.scale}function u(y,_,E,w){y.diffuse.value.copy(_.color),y.opacity.value=_.opacity,y.size.value=_.size*E,y.scale.value=w*.5,_.map&&(y.map.value=_.map,e(_.map,y.uvTransform)),_.alphaMap&&(y.alphaMap.value=_.alphaMap,e(_.alphaMap,y.alphaMapTransform)),_.alphaTest>0&&(y.alphaTest.value=_.alphaTest)}function h(y,_){y.diffuse.value.copy(_.color),y.opacity.value=_.opacity,y.rotation.value=_.rotation,_.map&&(y.map.value=_.map,e(_.map,y.mapTransform)),_.alphaMap&&(y.alphaMap.value=_.alphaMap,e(_.alphaMap,y.alphaMapTransform)),_.alphaTest>0&&(y.alphaTest.value=_.alphaTest)}function d(y,_){y.specular.value.copy(_.specular),y.shininess.value=Math.max(_.shininess,1e-4)}function f(y,_){_.gradientMap&&(y.gradientMap.value=_.gradientMap)}function m(y,_){y.metalness.value=_.metalness,_.metalnessMap&&(y.metalnessMap.value=_.metalnessMap,e(_.metalnessMap,y.metalnessMapTransform)),y.roughness.value=_.roughness,_.roughnessMap&&(y.roughnessMap.value=_.roughnessMap,e(_.roughnessMap,y.roughnessMapTransform)),_.envMap&&(y.envMapIntensity.value=_.envMapIntensity)}function g(y,_,E){y.ior.value=_.ior,_.sheen>0&&(y.sheenColor.value.copy(_.sheenColor).multiplyScalar(_.sheen),y.sheenRoughness.value=_.sheenRoughness,_.sheenColorMap&&(y.sheenColorMap.value=_.sheenColorMap,e(_.sheenColorMap,y.sheenColorMapTransform)),_.sheenRoughnessMap&&(y.sheenRoughnessMap.value=_.sheenRoughnessMap,e(_.sheenRoughnessMap,y.sheenRoughnessMapTransform))),_.clearcoat>0&&(y.clearcoat.value=_.clearcoat,y.clearcoatRoughness.value=_.clearcoatRoughness,_.clearcoatMap&&(y.clearcoatMap.value=_.clearcoatMap,e(_.clearcoatMap,y.clearcoatMapTransform)),_.clearcoatRoughnessMap&&(y.clearcoatRoughnessMap.value=_.clearcoatRoughnessMap,e(_.clearcoatRoughnessMap,y.clearcoatRoughnessMapTransform)),_.clearcoatNormalMap&&(y.clearcoatNormalMap.value=_.clearcoatNormalMap,e(_.clearcoatNormalMap,y.clearcoatNormalMapTransform),y.clearcoatNormalScale.value.copy(_.clearcoatNormalScale),_.side===fn&&y.clearcoatNormalScale.value.negate())),_.dispersion>0&&(y.dispersion.value=_.dispersion),_.iridescence>0&&(y.iridescence.value=_.iridescence,y.iridescenceIOR.value=_.iridescenceIOR,y.iridescenceThicknessMinimum.value=_.iridescenceThicknessRange[0],y.iridescenceThicknessMaximum.value=_.iridescenceThicknessRange[1],_.iridescenceMap&&(y.iridescenceMap.value=_.iridescenceMap,e(_.iridescenceMap,y.iridescenceMapTransform)),_.iridescenceThicknessMap&&(y.iridescenceThicknessMap.value=_.iridescenceThicknessMap,e(_.iridescenceThicknessMap,y.iridescenceThicknessMapTransform))),_.transmission>0&&(y.transmission.value=_.transmission,y.transmissionSamplerMap.value=E.texture,y.transmissionSamplerSize.value.set(E.width,E.height),_.transmissionMap&&(y.transmissionMap.value=_.transmissionMap,e(_.transmissionMap,y.transmissionMapTransform)),y.thickness.value=_.thickness,_.thicknessMap&&(y.thicknessMap.value=_.thicknessMap,e(_.thicknessMap,y.thicknessMapTransform)),y.attenuationDistance.value=_.attenuationDistance,y.attenuationColor.value.copy(_.attenuationColor)),_.anisotropy>0&&(y.anisotropyVector.value.set(_.anisotropy*Math.cos(_.anisotropyRotation),_.anisotropy*Math.sin(_.anisotropyRotation)),_.anisotropyMap&&(y.anisotropyMap.value=_.anisotropyMap,e(_.anisotropyMap,y.anisotropyMapTransform))),y.specularIntensity.value=_.specularIntensity,y.specularColor.value.copy(_.specularColor),_.specularColorMap&&(y.specularColorMap.value=_.specularColorMap,e(_.specularColorMap,y.specularColorMapTransform)),_.specularIntensityMap&&(y.specularIntensityMap.value=_.specularIntensityMap,e(_.specularIntensityMap,y.specularIntensityMapTransform))}function x(y,_){_.matcap&&(y.matcap.value=_.matcap)}function b(y,_){let E=t.get(_).light;y.referencePosition.value.setFromMatrixPosition(E.matrixWorld),y.nearDistance.value=E.shadow.camera.near,y.farDistance.value=E.shadow.camera.far}return{refreshFogUniforms:n,refreshMaterialUniforms:r}}function dE(i,t,e,n){let r={},s={},a=[],l=i.getParameter(i.MAX_UNIFORM_BUFFER_BINDINGS);function u(E,w){let S=w.program;n.uniformBlockBinding(E,S)}function h(E,w){let S=r[E.id];S===void 0&&(x(E),S=d(E),r[E.id]=S,E.addEventListener("dispose",y));let A=w.program;n.updateUBOMapping(E,A);let R=t.render.frame;s[E.id]!==R&&(m(E),s[E.id]=R)}function d(E){let w=f();E.__bindingPointIndex=w;let S=i.createBuffer(),A=E.__size,R=E.usage;return i.bindBuffer(i.UNIFORM_BUFFER,S),i.bufferData(i.UNIFORM_BUFFER,A,R),i.bindBuffer(i.UNIFORM_BUFFER,null),i.bindBufferBase(i.UNIFORM_BUFFER,w,S),S}function f(){for(let E=0;E<l;E++)if(a.indexOf(E)===-1)return a.push(E),E;return console.error("THREE.WebGLRenderer: Maximum number of simultaneously usable uniforms groups reached."),0}function m(E){let w=r[E.id],S=E.uniforms,A=E.__cache;i.bindBuffer(i.UNIFORM_BUFFER,w);for(let R=0,N=S.length;R<N;R++){let I=Array.isArray(S[R])?S[R]:[S[R]];for(let P=0,C=I.length;P<C;P++){let z=I[P];if(g(z,R,P,A)===!0){let L=z.__offset,X=Array.isArray(z.value)?z.value:[z.value],B=0;for(let q=0;q<X.length;q++){let W=X[q],$=b(W);typeof W=="number"||typeof W=="boolean"?(z.__data[0]=W,i.bufferSubData(i.UNIFORM_BUFFER,L+B,z.__data)):W.isMatrix3?(z.__data[0]=W.elements[0],z.__data[1]=W.elements[1],z.__data[2]=W.elements[2],z.__data[3]=0,z.__data[4]=W.elements[3],z.__data[5]=W.elements[4],z.__data[6]=W.elements[5],z.__data[7]=0,z.__data[8]=W.elements[6],z.__data[9]=W.elements[7],z.__data[10]=W.elements[8],z.__data[11]=0):(W.toArray(z.__data,B),B+=$.storage/Float32Array.BYTES_PER_ELEMENT)}i.bufferSubData(i.UNIFORM_BUFFER,L,z.__data)}}}i.bindBuffer(i.UNIFORM_BUFFER,null)}function g(E,w,S,A){let R=E.value,N=w+"_"+S;if(A[N]===void 0)return typeof R=="number"||typeof R=="boolean"?A[N]=R:A[N]=R.clone(),!0;{let I=A[N];if(typeof R=="number"||typeof R=="boolean"){if(I!==R)return A[N]=R,!0}else if(I.equals(R)===!1)return I.copy(R),!0}return!1}function x(E){let w=E.uniforms,S=0,A=16;for(let N=0,I=w.length;N<I;N++){let P=Array.isArray(w[N])?w[N]:[w[N]];for(let C=0,z=P.length;C<z;C++){let L=P[C],X=Array.isArray(L.value)?L.value:[L.value];for(let B=0,q=X.length;B<q;B++){let W=X[B],$=b(W),G=S%A,j=G%$.boundary,nt=G+j;S+=j,nt!==0&&A-nt<$.storage&&(S+=A-nt),L.__data=new Float32Array($.storage/Float32Array.BYTES_PER_ELEMENT),L.__offset=S,S+=$.storage}}}let R=S%A;return R>0&&(S+=A-R),E.__size=S,E.__cache={},this}function b(E){let w={boundary:0,storage:0};return typeof E=="number"||typeof E=="boolean"?(w.boundary=4,w.storage=4):E.isVector2?(w.boundary=8,w.storage=8):E.isVector3||E.isColor?(w.boundary=16,w.storage=12):E.isVector4?(w.boundary=16,w.storage=16):E.isMatrix3?(w.boundary=48,w.storage=48):E.isMatrix4?(w.boundary=64,w.storage=64):E.isTexture?console.warn("THREE.WebGLRenderer: Texture samplers can not be part of an uniforms group."):console.warn("THREE.WebGLRenderer: Unsupported uniform value type.",E),w}function y(E){let w=E.target;w.removeEventListener("dispose",y);let S=a.indexOf(w.__bindingPointIndex);a.splice(S,1),i.deleteBuffer(r[w.id]),delete r[w.id],delete s[w.id]}function _(){for(let E in r)i.deleteBuffer(r[E]);a=[],r={},s={}}return{bind:u,update:h,dispose:_}}var pg=class{constructor(t={}){let{canvas:e=zm(),context:n=null,depth:r=!0,stencil:s=!1,alpha:a=!1,antialias:l=!1,premultipliedAlpha:u=!0,preserveDrawingBuffer:h=!1,powerPreference:d="default",failIfMajorPerformanceCaveat:f=!1,reversedDepthBuffer:m=!1}=t;this.isWebGLRenderer=!0;let g;if(n!==null){if(typeof WebGLRenderingContext<"u"&&n instanceof WebGLRenderingContext)throw new Error("THREE.WebGLRenderer: WebGL 1 is not supported since r163.");g=n.getContextAttributes().alpha}else g=a;let x=new Uint32Array(4),b=new Int32Array(4),y=null,_=null,E=[],w=[];this.domElement=e,this.debug={checkShaderErrors:!0,onShaderError:null},this.autoClear=!0,this.autoClearColor=!0,this.autoClearDepth=!0,this.autoClearStencil=!0,this.sortObjects=!0,this.clippingPlanes=[],this.localClippingEnabled=!1,this.toneMapping=hr,this.toneMappingExposure=1,this.transmissionResolutionScale=1;let S=this,A=!1;this._outputColorSpace=wn;let R=0,N=0,I=null,P=-1,C=null,z=new De,L=new De,X=null,B=new $t(0),q=0,W=e.width,$=e.height,G=1,j=null,nt=null,_t=new De(0,0,W,$),Ft=new De(0,0,W,$),Ht=!1,Kt=new to,ee=!1,at=!1,ot=new Le,xt=new K,It=new De,At={background:null,fog:null,environment:null,overrideMaterial:null,isScene:!0},ft=!1;function Pt(){return I===null?G:1}let Y=n;function he(k,tt){return e.getContext(k,tt)}try{let k={alpha:!0,depth:r,stencil:s,antialias:l,premultipliedAlpha:u,preserveDrawingBuffer:h,powerPreference:d,failIfMajorPerformanceCaveat:f};if("setAttribute"in e&&e.setAttribute("data-engine",`three.js r${"180"}`),e.addEventListener("webglcontextlost",Lt,!1),e.addEventListener("webglcontextrestored",Xt,!1),e.addEventListener("webglcontextcreationerror",Et,!1),Y===null){let tt="webgl2";if(Y=he(tt,k),Y===null)throw he(tt)?new Error("Error creating WebGL context with your selected attributes."):new Error("Error creating WebGL context.")}}catch(k){throw console.error("THREE.WebGLRenderer: "+k.message),k}let Gt,Zt,Vt,Ae,ht,Dt,fe,ne,V,U,Q,dt,yt,st,Bt,Ct,jt,Jt,Mt,Nt,le,Qt,Ot,pe;function Z(){Gt=new IM(Y),Gt.init(),Qt=new cE(Y,Gt),Zt=new wM(Y,Gt,t,Qt),Vt=new oE(Y,Gt),Zt.reversedDepthBuffer&&m&&Vt.buffers.depth.setReversed(!0),Ae=new LM(Y),ht=new $w,Dt=new aE(Y,Gt,Vt,ht,Zt,Qt,Ae),fe=new TM(S),ne=new PM(S),V=new z1(Y),Ot=new SM(Y,V),U=new DM(Y,V,Ae,Ot),Q=new NM(Y,U,V,Ae),Mt=new UM(Y,Zt,Dt),Ct=new EM(ht),dt=new qw(S,fe,ne,Gt,Zt,Ot,Ct),yt=new fE(S,ht),st=new jw,Bt=new eE(Gt),Jt=new bM(S,fe,ne,Vt,Q,g,u),jt=new rE(S,Q,Zt),pe=new dE(Y,Ae,Zt,Vt),Nt=new MM(Y,Gt,Ae),le=new FM(Y,Gt,Ae),Ae.programs=dt.programs,S.capabilities=Zt,S.extensions=Gt,S.properties=ht,S.renderLists=st,S.shadowMap=jt,S.state=Vt,S.info=Ae}Z();let Rt=new Df(S,Y);this.xr=Rt,this.getContext=function(){return Y},this.getContextAttributes=function(){return Y.getContextAttributes()},this.forceContextLoss=function(){let k=Gt.get("WEBGL_lose_context");k&&k.loseContext()},this.forceContextRestore=function(){let k=Gt.get("WEBGL_lose_context");k&&k.restoreContext()},this.getPixelRatio=function(){return G},this.setPixelRatio=function(k){k!==void 0&&(G=k,this.setSize(W,$,!1))},this.getSize=function(k){return k.set(W,$)},this.setSize=function(k,tt,lt=!0){if(Rt.isPresenting){console.warn("THREE.WebGLRenderer: Can't change size while VR device is presenting.");return}W=k,$=tt,e.width=Math.floor(k*G),e.height=Math.floor(tt*G),lt===!0&&(e.style.width=k+"px",e.style.height=tt+"px"),this.setViewport(0,0,k,tt)},this.getDrawingBufferSize=function(k){return k.set(W*G,$*G).floor()},this.setDrawingBufferSize=function(k,tt,lt){W=k,$=tt,G=lt,e.width=Math.floor(k*lt),e.height=Math.floor(tt*lt),this.setViewport(0,0,k,tt)},this.getCurrentViewport=function(k){return k.copy(z)},this.getViewport=function(k){return k.copy(_t)},this.setViewport=function(k,tt,lt,it){k.isVector4?_t.set(k.x,k.y,k.z,k.w):_t.set(k,tt,lt,it),Vt.viewport(z.copy(_t).multiplyScalar(G).round())},this.getScissor=function(k){return k.copy(Ft)},this.setScissor=function(k,tt,lt,it){k.isVector4?Ft.set(k.x,k.y,k.z,k.w):Ft.set(k,tt,lt,it),Vt.scissor(L.copy(Ft).multiplyScalar(G).round())},this.getScissorTest=function(){return Ht},this.setScissorTest=function(k){Vt.setScissorTest(Ht=k)},this.setOpaqueSort=function(k){j=k},this.setTransparentSort=function(k){nt=k},this.getClearColor=function(k){return k.copy(Jt.getClearColor())},this.setClearColor=function(){Jt.setClearColor(...arguments)},this.getClearAlpha=function(){return Jt.getClearAlpha()},this.setClearAlpha=function(){Jt.setClearAlpha(...arguments)},this.clear=function(k=!0,tt=!0,lt=!0){let it=0;if(k){let et=!1;if(I!==null){let Tt=I.texture.format;et=Tt===Rl||Tt===Cl||Tt===Al}if(et){let Tt=I.texture.type,Ut=Tt===Ai||Tt===Ir||Tt===no||Tt===ro||Tt===wl||Tt===El,qt=Jt.getClearColor(),zt=Jt.getClearAlpha(),ae=qt.r,ce=qt.g,re=qt.b;Ut?(x[0]=ae,x[1]=ce,x[2]=re,x[3]=zt,Y.clearBufferuiv(Y.COLOR,0,x)):(b[0]=ae,b[1]=ce,b[2]=re,b[3]=zt,Y.clearBufferiv(Y.COLOR,0,b))}else it|=Y.COLOR_BUFFER_BIT}tt&&(it|=Y.DEPTH_BUFFER_BIT),lt&&(it|=Y.STENCIL_BUFFER_BIT,this.state.buffers.stencil.setMask(4294967295)),Y.clear(it)},this.clearColor=function(){this.clear(!0,!1,!1)},this.clearDepth=function(){this.clear(!1,!0,!1)},this.clearStencil=function(){this.clear(!1,!1,!0)},this.dispose=function(){e.removeEventListener("webglcontextlost",Lt,!1),e.removeEventListener("webglcontextrestored",Xt,!1),e.removeEventListener("webglcontextcreationerror",Et,!1),Jt.dispose(),st.dispose(),Bt.dispose(),ht.dispose(),fe.dispose(),ne.dispose(),Q.dispose(),Ot.dispose(),pe.dispose(),dt.dispose(),Rt.dispose(),Rt.removeEventListener("sessionstart",nn),Rt.removeEventListener("sessionend",Zn),Zi.stop()};function Lt(k){k.preventDefault(),console.log("THREE.WebGLRenderer: Context Lost."),A=!0}function Xt(){console.log("THREE.WebGLRenderer: Context Restored."),A=!1;let k=Ae.autoReset,tt=jt.enabled,lt=jt.autoUpdate,it=jt.needsUpdate,et=jt.type;Z(),Ae.autoReset=k,jt.enabled=tt,jt.autoUpdate=lt,jt.needsUpdate=it,jt.type=et}function Et(k){console.error("THREE.WebGLRenderer: A WebGL context could not be created. Reason: ",k.statusMessage)}function vt(k){let tt=k.target;tt.removeEventListener("dispose",vt),Wt(tt)}function Wt(k){ct(k),ht.remove(k)}function ct(k){let tt=ht.get(k).programs;tt!==void 0&&(tt.forEach(function(lt){dt.releaseProgram(lt)}),k.isShaderMaterial&&dt.releaseShaderCache(k))}this.renderBufferDirect=function(k,tt,lt,it,et,Tt){tt===null&&(tt=At);let Ut=et.isMesh&&et.matrixWorld.determinant()<0,qt=vo(k,tt,lt,it,et);Vt.setMaterial(it,Ut);let zt=lt.index,ae=1;if(it.wireframe===!0){if(zt=U.getWireframeAttribute(lt),zt===void 0)return;ae=2}let ce=lt.drawRange,re=lt.attributes.position,de=ce.start*ae,Ce=(ce.start+ce.count)*ae;Tt!==null&&(de=Math.max(de,Tt.start*ae),Ce=Math.min(Ce,(Tt.start+Tt.count)*ae)),zt!==null?(de=Math.max(de,0),Ce=Math.min(Ce,zt.count)):re!=null&&(de=Math.max(de,0),Ce=Math.min(Ce,re.count));let Yt=Ce-de;if(Yt<0||Yt===1/0)return;Ot.setup(et,it,qt,lt,zt);let Ue,Pe=Nt;if(zt!==null&&(Ue=V.get(zt),Pe=le,Pe.setIndex(Ue)),et.isMesh)it.wireframe===!0?(Vt.setLineWidth(it.wireframeLinewidth*Pt()),Pe.setMode(Y.LINES)):Pe.setMode(Y.TRIANGLES);else if(et.isLine){let oe=it.linewidth;oe===void 0&&(oe=1),Vt.setLineWidth(oe*Pt()),et.isLineSegments?Pe.setMode(Y.LINES):et.isLineLoop?Pe.setMode(Y.LINE_LOOP):Pe.setMode(Y.LINE_STRIP)}else et.isPoints?Pe.setMode(Y.POINTS):et.isSprite&&Pe.setMode(Y.TRIANGLES);if(et.isBatchedMesh)if(et._multiDrawInstances!==null)Js("THREE.WebGLRenderer: renderMultiDrawInstances has been deprecated and will be removed in r184. Append to renderMultiDraw arguments and use indirection."),Pe.renderMultiDrawInstances(et._multiDrawStarts,et._multiDrawCounts,et._multiDrawCount,et._multiDrawInstances);else if(Gt.get("WEBGL_multi_draw"))Pe.renderMultiDraw(et._multiDrawStarts,et._multiDrawCounts,et._multiDrawCount);else{let oe=et._multiDrawStarts,Ne=et._multiDrawCounts,Ee=et._multiDrawCount,dn=zt?V.get(zt).bytesPerElement:1,dr=ht.get(it).currentProgram.getUniforms();for(let rn=0;rn<Ee;rn++)dr.setValue(Y,"_gl_DrawID",rn),Pe.render(oe[rn]/dn,Ne[rn])}else if(et.isInstancedMesh)Pe.renderInstances(de,Yt,et.count);else if(lt.isInstancedBufferGeometry){let oe=lt._maxInstanceCount!==void 0?lt._maxInstanceCount:1/0,Ne=Math.min(lt.instanceCount,oe);Pe.renderInstances(de,Yt,Ne)}else Pe.render(de,Yt)};function pt(k,tt,lt){k.transparent===!0&&k.side===Rn&&k.forceSinglePass===!1?(k.side=fn,k.needsUpdate=!0,xs(k,tt,lt),k.side=Mi,k.needsUpdate=!0,xs(k,tt,lt),k.side=Rn):xs(k,tt,lt)}this.compile=function(k,tt,lt=null){lt===null&&(lt=k),_=Bt.get(lt),_.init(tt),w.push(_),lt.traverseVisible(function(et){et.isLight&&et.layers.test(tt.layers)&&(_.pushLight(et),et.castShadow&&_.pushShadow(et))}),k!==lt&&k.traverseVisible(function(et){et.isLight&&et.layers.test(tt.layers)&&(_.pushLight(et),et.castShadow&&_.pushShadow(et))}),_.setupLights();let it=new Set;return k.traverse(function(et){if(!(et.isMesh||et.isPoints||et.isLine||et.isSprite))return;let Tt=et.material;if(Tt)if(Array.isArray(Tt))for(let Ut=0;Ut<Tt.length;Ut++){let qt=Tt[Ut];pt(qt,lt,et),it.add(qt)}else pt(Tt,lt,et),it.add(Tt)}),_=w.pop(),it},this.compileAsync=function(k,tt,lt=null){let it=this.compile(k,tt,lt);return new Promise(et=>{function Tt(){if(it.forEach(function(Ut){ht.get(Ut).currentProgram.isReady()&&it.delete(Ut)}),it.size===0){et(k);return}setTimeout(Tt,10)}Gt.get("KHR_parallel_shader_compile")!==null?Tt():setTimeout(Tt,10)})};let ve=null;function jn(k){ve&&ve(k)}function nn(){Zi.stop()}function Zn(){Zi.start()}let Zi=new mg;Zi.setAnimationLoop(jn),typeof self<"u"&&Zi.setContext(self),this.setAnimationLoop=function(k){ve=k,Rt.setAnimationLoop(k),k===null?Zi.stop():Zi.start()},Rt.addEventListener("sessionstart",nn),Rt.addEventListener("sessionend",Zn),this.render=function(k,tt){if(tt!==void 0&&tt.isCamera!==!0){console.error("THREE.WebGLRenderer.render: camera is not an instance of THREE.Camera.");return}if(A===!0)return;if(k.matrixWorldAutoUpdate===!0&&k.updateMatrixWorld(),tt.parent===null&&tt.matrixWorldAutoUpdate===!0&&tt.updateMatrixWorld(),Rt.enabled===!0&&Rt.isPresenting===!0&&(Rt.cameraAutoUpdate===!0&&Rt.updateCamera(tt),tt=Rt.getCamera()),k.isScene===!0&&k.onBeforeRender(S,k,tt,I),_=Bt.get(k,w.length),_.init(tt),w.push(_),ot.multiplyMatrices(tt.projectionMatrix,tt.matrixWorldInverse),Kt.setFromProjectionMatrix(ot,bi,tt.reversedDepth),at=this.localClippingEnabled,ee=Ct.init(this.clippingPlanes,at),y=st.get(k,E.length),y.init(),E.push(y),Rt.enabled===!0&&Rt.isPresenting===!0){let Tt=S.xr.getDepthSensingMesh();Tt!==null&&On(Tt,tt,-1/0,S.sortObjects)}On(k,tt,0,S.sortObjects),y.finish(),S.sortObjects===!0&&y.sort(j,nt),ft=Rt.enabled===!1||Rt.isPresenting===!1||Rt.hasDepthSensing()===!1,ft&&Jt.addToRenderList(y,k),this.info.render.frame++,ee===!0&&Ct.beginShadows();let lt=_.state.shadowsArray;jt.render(lt,k,tt),ee===!0&&Ct.endShadows(),this.info.autoReset===!0&&this.info.reset();let it=y.opaque,et=y.transmissive;if(_.setupLights(),tt.isArrayCamera){let Tt=tt.cameras;if(et.length>0)for(let Ut=0,qt=Tt.length;Ut<qt;Ut++){let zt=Tt[Ut];Ua(it,et,k,zt)}ft&&Jt.render(k);for(let Ut=0,qt=Tt.length;Ut<qt;Ut++){let zt=Tt[Ut];kr(y,k,zt,zt.viewport)}}else et.length>0&&Ua(it,et,k,tt),ft&&Jt.render(k),kr(y,k,tt);I!==null&&N===0&&(Dt.updateMultisampleRenderTarget(I),Dt.updateRenderTargetMipmap(I)),k.isScene===!0&&k.onAfterRender(S,k,tt),Ot.resetDefaultState(),P=-1,C=null,w.pop(),w.length>0?(_=w[w.length-1],ee===!0&&Ct.setGlobalState(S.clippingPlanes,_.state.camera)):_=null,E.pop(),E.length>0?y=E[E.length-1]:y=null};function On(k,tt,lt,it){if(k.visible===!1)return;if(k.layers.test(tt.layers)){if(k.isGroup)lt=k.renderOrder;else if(k.isLOD)k.autoUpdate===!0&&k.update(tt);else if(k.isLight)_.pushLight(k),k.castShadow&&_.pushShadow(k);else if(k.isSprite){if(!k.frustumCulled||Kt.intersectsSprite(k)){it&&It.setFromMatrixPosition(k.matrixWorld).applyMatrix4(ot);let Ut=Q.update(k),qt=k.material;qt.visible&&y.push(k,Ut,qt,lt,It.z,null)}}else if((k.isMesh||k.isLine||k.isPoints)&&(!k.frustumCulled||Kt.intersectsObject(k))){let Ut=Q.update(k),qt=k.material;if(it&&(k.boundingSphere!==void 0?(k.boundingSphere===null&&k.computeBoundingSphere(),It.copy(k.boundingSphere.center)):(Ut.boundingSphere===null&&Ut.computeBoundingSphere(),It.copy(Ut.boundingSphere.center)),It.applyMatrix4(k.matrixWorld).applyMatrix4(ot)),Array.isArray(qt)){let zt=Ut.groups;for(let ae=0,ce=zt.length;ae<ce;ae++){let re=zt[ae],de=qt[re.materialIndex];de&&de.visible&&y.push(k,Ut,de,lt,It.z,re)}}else qt.visible&&y.push(k,Ut,qt,lt,It.z,null)}}let Tt=k.children;for(let Ut=0,qt=Tt.length;Ut<qt;Ut++)On(Tt[Ut],tt,lt,it)}function kr(k,tt,lt,it){let et=k.opaque,Tt=k.transmissive,Ut=k.transparent;_.setupLightsView(lt),ee===!0&&Ct.setGlobalState(S.clippingPlanes,lt),it&&Vt.viewport(z.copy(it)),et.length>0&&ys(et,tt,lt),Tt.length>0&&ys(Tt,tt,lt),Ut.length>0&&ys(Ut,tt,lt),Vt.buffers.depth.setTest(!0),Vt.buffers.depth.setMask(!0),Vt.buffers.color.setMask(!0),Vt.setPolygonOffset(!1)}function Ua(k,tt,lt,it){if((lt.isScene===!0?lt.overrideMaterial:null)!==null)return;_.state.transmissionRenderTarget[it.id]===void 0&&(_.state.transmissionRenderTarget[it.id]=new Wi(1,1,{generateMipmaps:!0,type:Gt.has("EXT_color_buffer_half_float")||Gt.has("EXT_color_buffer_float")?io:Ai,minFilter:oi,samples:4,stencilBuffer:s,resolveDepthBuffer:!1,resolveStencilBuffer:!1,colorSpace:Te.workingColorSpace}));let Tt=_.state.transmissionRenderTarget[it.id],Ut=it.viewport||z;Tt.setSize(Ut.z*S.transmissionResolutionScale,Ut.w*S.transmissionResolutionScale);let qt=S.getRenderTarget(),zt=S.getActiveCubeFace(),ae=S.getActiveMipmapLevel();S.setRenderTarget(Tt),S.getClearColor(B),q=S.getClearAlpha(),q<1&&S.setClearColor(16777215,.5),S.clear(),ft&&Jt.render(lt);let ce=S.toneMapping;S.toneMapping=hr;let re=it.viewport;if(it.viewport!==void 0&&(it.viewport=void 0),_.setupLightsView(it),ee===!0&&Ct.setGlobalState(S.clippingPlanes,it),ys(k,lt,it),Dt.updateMultisampleRenderTarget(Tt),Dt.updateRenderTargetMipmap(Tt),Gt.has("WEBGL_multisampled_render_to_texture")===!1){let de=!1;for(let Ce=0,Yt=tt.length;Ce<Yt;Ce++){let Ue=tt[Ce],Pe=Ue.object,oe=Ue.geometry,Ne=Ue.material,Ee=Ue.group;if(Ne.side===Rn&&Pe.layers.test(it.layers)){let dn=Ne.side;Ne.side=fn,Ne.needsUpdate=!0,Jn(Pe,lt,it,oe,Ne,Ee),Ne.side=dn,Ne.needsUpdate=!0,de=!0}}de===!0&&(Dt.updateMultisampleRenderTarget(Tt),Dt.updateRenderTargetMipmap(Tt))}S.setRenderTarget(qt,zt,ae),S.setClearColor(B,q),re!==void 0&&(it.viewport=re),S.toneMapping=ce}function ys(k,tt,lt){let it=tt.isScene===!0?tt.overrideMaterial:null;for(let et=0,Tt=k.length;et<Tt;et++){let Ut=k[et],qt=Ut.object,zt=Ut.geometry,ae=Ut.group,ce=Ut.material;ce.allowOverride===!0&&it!==null&&(ce=it),qt.layers.test(lt.layers)&&Jn(qt,tt,lt,zt,ce,ae)}}function Jn(k,tt,lt,it,et,Tt){k.onBeforeRender(S,tt,lt,it,et,Tt),k.modelViewMatrix.multiplyMatrices(lt.matrixWorldInverse,k.matrixWorld),k.normalMatrix.getNormalMatrix(k.modelViewMatrix),et.onBeforeRender(S,tt,lt,it,k,Tt),et.transparent===!0&&et.side===Rn&&et.forceSinglePass===!1?(et.side=fn,et.needsUpdate=!0,S.renderBufferDirect(lt,tt,it,et,k,Tt),et.side=Mi,et.needsUpdate=!0,S.renderBufferDirect(lt,tt,it,et,k,Tt),et.side=Rn):S.renderBufferDirect(lt,tt,it,et,k,Tt),k.onAfterRender(S,tt,lt,it,et,Tt)}function xs(k,tt,lt){tt.isScene!==!0&&(tt=At);let it=ht.get(k),et=_.state.lights,Tt=_.state.shadowsArray,Ut=et.state.version,qt=dt.getParameters(k,et.state,Tt,tt,lt),zt=dt.getProgramCacheKey(qt),ae=it.programs;it.environment=k.isMeshStandardMaterial?tt.environment:null,it.fog=tt.fog,it.envMap=(k.isMeshStandardMaterial?ne:fe).get(k.envMap||it.environment),it.envMapRotation=it.environment!==null&&k.envMap===null?tt.environmentRotation:k.envMapRotation,ae===void 0&&(k.addEventListener("dispose",vt),ae=new Map,it.programs=ae);let ce=ae.get(zt);if(ce!==void 0){if(it.currentProgram===ce&&it.lightsStateVersion===Ut)return zr(k,qt),ce}else qt.uniforms=dt.getUniforms(k),k.onBeforeCompile(qt,S),ce=dt.acquireProgram(qt,zt),ae.set(zt,ce),it.uniforms=qt.uniforms;let re=it.uniforms;return(!k.isShaderMaterial&&!k.isRawShaderMaterial||k.clipping===!0)&&(re.clippingPlanes=Ct.uniform),zr(k,qt),it.needsLights=Eh(k),it.lightsStateVersion=Ut,it.needsLights&&(re.ambientLightColor.value=et.state.ambient,re.lightProbe.value=et.state.probe,re.directionalLights.value=et.state.directional,re.directionalLightShadows.value=et.state.directionalShadow,re.spotLights.value=et.state.spot,re.spotLightShadows.value=et.state.spotShadow,re.rectAreaLights.value=et.state.rectArea,re.ltc_1.value=et.state.rectAreaLTC1,re.ltc_2.value=et.state.rectAreaLTC2,re.pointLights.value=et.state.point,re.pointLightShadows.value=et.state.pointShadow,re.hemisphereLights.value=et.state.hemi,re.directionalShadowMap.value=et.state.directionalShadowMap,re.directionalShadowMatrix.value=et.state.directionalShadowMatrix,re.spotShadowMap.value=et.state.spotShadowMap,re.spotLightMatrix.value=et.state.spotLightMatrix,re.spotLightMap.value=et.state.spotLightMap,re.pointShadowMap.value=et.state.pointShadowMap,re.pointShadowMatrix.value=et.state.pointShadowMatrix),it.currentProgram=ce,it.uniformsList=null,ce}function Br(k){if(k.uniformsList===null){let tt=k.currentProgram.getUniforms();k.uniformsList=co.seqWithValue(tt.seq,k.uniforms)}return k.uniformsList}function zr(k,tt){let lt=ht.get(k);lt.outputColorSpace=tt.outputColorSpace,lt.batching=tt.batching,lt.batchingColor=tt.batchingColor,lt.instancing=tt.instancing,lt.instancingColor=tt.instancingColor,lt.instancingMorph=tt.instancingMorph,lt.skinning=tt.skinning,lt.morphTargets=tt.morphTargets,lt.morphNormals=tt.morphNormals,lt.morphColors=tt.morphColors,lt.morphTargetsCount=tt.morphTargetsCount,lt.numClippingPlanes=tt.numClippingPlanes,lt.numIntersection=tt.numClipIntersection,lt.vertexAlphas=tt.vertexAlphas,lt.vertexTangents=tt.vertexTangents,lt.toneMapping=tt.toneMapping}function vo(k,tt,lt,it,et){tt.isScene!==!0&&(tt=At),Dt.resetTextureUnits();let Tt=tt.fog,Ut=it.isMeshStandardMaterial?tt.environment:null,qt=I===null?S.outputColorSpace:I.isXRRenderTarget===!0?I.texture.colorSpace:cs,zt=(it.isMeshStandardMaterial?ne:fe).get(it.envMap||Ut),ae=it.vertexColors===!0&&!!lt.attributes.color&&lt.attributes.color.itemSize===4,ce=!!lt.attributes.tangent&&(!!it.normalMap||it.anisotropy>0),re=!!lt.morphAttributes.position,de=!!lt.morphAttributes.normal,Ce=!!lt.morphAttributes.color,Yt=hr;it.toneMapped&&(I===null||I.isXRRenderTarget===!0)&&(Yt=S.toneMapping);let Ue=lt.morphAttributes.position||lt.morphAttributes.normal||lt.morphAttributes.color,Pe=Ue!==void 0?Ue.length:0,oe=ht.get(it),Ne=_.state.lights;if(ee===!0&&(at===!0||k!==C)){let sn=k===C&&it.id===P;Ct.setState(it,k,sn)}let Ee=!1;it.version===oe.__version?(oe.needsLights&&oe.lightsStateVersion!==Ne.state.version||oe.outputColorSpace!==qt||et.isBatchedMesh&&oe.batching===!1||!et.isBatchedMesh&&oe.batching===!0||et.isBatchedMesh&&oe.batchingColor===!0&&et.colorTexture===null||et.isBatchedMesh&&oe.batchingColor===!1&&et.colorTexture!==null||et.isInstancedMesh&&oe.instancing===!1||!et.isInstancedMesh&&oe.instancing===!0||et.isSkinnedMesh&&oe.skinning===!1||!et.isSkinnedMesh&&oe.skinning===!0||et.isInstancedMesh&&oe.instancingColor===!0&&et.instanceColor===null||et.isInstancedMesh&&oe.instancingColor===!1&&et.instanceColor!==null||et.isInstancedMesh&&oe.instancingMorph===!0&&et.morphTexture===null||et.isInstancedMesh&&oe.instancingMorph===!1&&et.morphTexture!==null||oe.envMap!==zt||it.fog===!0&&oe.fog!==Tt||oe.numClippingPlanes!==void 0&&(oe.numClippingPlanes!==Ct.numPlanes||oe.numIntersection!==Ct.numIntersection)||oe.vertexAlphas!==ae||oe.vertexTangents!==ce||oe.morphTargets!==re||oe.morphNormals!==de||oe.morphColors!==Ce||oe.toneMapping!==Yt||oe.morphTargetsCount!==Pe)&&(Ee=!0):(Ee=!0,oe.__version=it.version);let dn=oe.currentProgram;Ee===!0&&(dn=xs(it,tt,et));let dr=!1,rn=!1,Vr=!1,Oe=dn.getUniforms(),D=oe.uniforms;if(Vt.useProgram(dn.program)&&(dr=!0,rn=!0,Vr=!0),it.id!==P&&(P=it.id,rn=!0),dr||C!==k){Vt.buffers.depth.getReversed()&&k.reversedDepth!==!0&&(k._reversedDepth=!0,k.updateProjectionMatrix()),Oe.setValue(Y,"projectionMatrix",k.projectionMatrix),Oe.setValue(Y,"viewMatrix",k.matrixWorldInverse);let We=Oe.map.cameraPosition;We!==void 0&&We.setValue(Y,xt.setFromMatrixPosition(k.matrixWorld)),Zt.logarithmicDepthBuffer&&Oe.setValue(Y,"logDepthBufFC",2/(Math.log(k.far+1)/Math.LN2)),(it.isMeshPhongMaterial||it.isMeshToonMaterial||it.isMeshLambertMaterial||it.isMeshBasicMaterial||it.isMeshStandardMaterial||it.isShaderMaterial)&&Oe.setValue(Y,"isOrthographic",k.isOrthographicCamera===!0),C!==k&&(C=k,rn=!0,Vr=!0)}if(et.isSkinnedMesh){Oe.setOptional(Y,et,"bindMatrix"),Oe.setOptional(Y,et,"bindMatrixInverse");let sn=et.skeleton;sn&&(sn.boneTexture===null&&sn.computeBoneTexture(),Oe.setValue(Y,"boneTexture",sn.boneTexture,Dt))}et.isBatchedMesh&&(Oe.setOptional(Y,et,"batchingTexture"),Oe.setValue(Y,"batchingTexture",et._matricesTexture,Dt),Oe.setOptional(Y,et,"batchingIdTexture"),Oe.setValue(Y,"batchingIdTexture",et._indirectTexture,Dt),Oe.setOptional(Y,et,"batchingColorTexture"),et._colorsTexture!==null&&Oe.setValue(Y,"batchingColorTexture",et._colorsTexture,Dt));let be=lt.morphAttributes;if((be.position!==void 0||be.normal!==void 0||be.color!==void 0)&&Mt.update(et,lt,dn),(rn||oe.receiveShadow!==et.receiveShadow)&&(oe.receiveShadow=et.receiveShadow,Oe.setValue(Y,"receiveShadow",et.receiveShadow)),it.isMeshGouraudMaterial&&it.envMap!==null&&(D.envMap.value=zt,D.flipEnvMap.value=zt.isCubeTexture&&zt.isRenderTargetTexture===!1?-1:1),it.isMeshStandardMaterial&&it.envMap===null&&tt.environment!==null&&(D.envMapIntensity.value=tt.environmentIntensity),rn&&(Oe.setValue(Y,"toneMappingExposure",S.toneMappingExposure),oe.needsLights&&wh(D,Vr),Tt&&it.fog===!0&&yt.refreshFogUniforms(D,Tt),yt.refreshMaterialUniforms(D,it,G,$,_.state.transmissionRenderTarget[k.id]),co.upload(Y,Br(oe),D,Dt)),it.isShaderMaterial&&it.uniformsNeedUpdate===!0&&(co.upload(Y,Br(oe),D,Dt),it.uniformsNeedUpdate=!1),it.isSpriteMaterial&&Oe.setValue(Y,"center",et.center),Oe.setValue(Y,"modelViewMatrix",et.modelViewMatrix),Oe.setValue(Y,"normalMatrix",et.normalMatrix),Oe.setValue(Y,"modelMatrix",et.matrixWorld),it.isShaderMaterial||it.isRawShaderMaterial){let sn=it.uniformsGroups;for(let We=0,Pi=sn.length;We<Pi;We++){let Ji=sn[We];pe.update(Ji,dn),pe.bind(Ji,dn)}}return dn}function wh(k,tt){k.ambientLightColor.needsUpdate=tt,k.lightProbe.needsUpdate=tt,k.directionalLights.needsUpdate=tt,k.directionalLightShadows.needsUpdate=tt,k.pointLights.needsUpdate=tt,k.pointLightShadows.needsUpdate=tt,k.spotLights.needsUpdate=tt,k.spotLightShadows.needsUpdate=tt,k.rectAreaLights.needsUpdate=tt,k.hemisphereLights.needsUpdate=tt}function Eh(k){return k.isMeshLambertMaterial||k.isMeshToonMaterial||k.isMeshPhongMaterial||k.isMeshStandardMaterial||k.isShadowMaterial||k.isShaderMaterial&&k.lights===!0}this.getActiveCubeFace=function(){return R},this.getActiveMipmapLevel=function(){return N},this.getRenderTarget=function(){return I},this.setRenderTargetTextures=function(k,tt,lt){let it=ht.get(k);it.__autoAllocateDepthBuffer=k.resolveDepthBuffer===!1,it.__autoAllocateDepthBuffer===!1&&(it.__useRenderToTexture=!1),ht.get(k.texture).__webglTexture=tt,ht.get(k.depthTexture).__webglTexture=it.__autoAllocateDepthBuffer?void 0:lt,it.__hasExternalTextures=!0},this.setRenderTargetFramebuffer=function(k,tt){let lt=ht.get(k);lt.__webglFramebuffer=tt,lt.__useDefaultFramebuffer=tt===void 0};let Th=Y.createFramebuffer();this.setRenderTarget=function(k,tt=0,lt=0){I=k,R=tt,N=lt;let it=!0,et=null,Tt=!1,Ut=!1;if(k){let zt=ht.get(k);if(zt.__useDefaultFramebuffer!==void 0)Vt.bindFramebuffer(Y.FRAMEBUFFER,null),it=!1;else if(zt.__webglFramebuffer===void 0)Dt.setupRenderTarget(k);else if(zt.__hasExternalTextures)Dt.rebindTextures(k,ht.get(k.texture).__webglTexture,ht.get(k.depthTexture).__webglTexture);else if(k.depthBuffer){let re=k.depthTexture;if(zt.__boundDepthTexture!==re){if(re!==null&&ht.has(re)&&(k.width!==re.image.width||k.height!==re.image.height))throw new Error("WebGLRenderTarget: Attached DepthTexture is initialized to the incorrect size.");Dt.setupDepthRenderbuffer(k)}}let ae=k.texture;(ae.isData3DTexture||ae.isDataArrayTexture||ae.isCompressedArrayTexture)&&(Ut=!0);let ce=ht.get(k).__webglFramebuffer;k.isWebGLCubeRenderTarget?(Array.isArray(ce[tt])?et=ce[tt][lt]:et=ce[tt],Tt=!0):k.samples>0&&Dt.useMultisampledRTT(k)===!1?et=ht.get(k).__webglMultisampledFramebuffer:Array.isArray(ce)?et=ce[lt]:et=ce,z.copy(k.viewport),L.copy(k.scissor),X=k.scissorTest}else z.copy(_t).multiplyScalar(G).floor(),L.copy(Ft).multiplyScalar(G).floor(),X=Ht;if(lt!==0&&(et=Th),Vt.bindFramebuffer(Y.FRAMEBUFFER,et)&&it&&Vt.drawBuffers(k,et),Vt.viewport(z),Vt.scissor(L),Vt.setScissorTest(X),Tt){let zt=ht.get(k.texture);Y.framebufferTexture2D(Y.FRAMEBUFFER,Y.COLOR_ATTACHMENT0,Y.TEXTURE_CUBE_MAP_POSITIVE_X+tt,zt.__webglTexture,lt)}else if(Ut){let zt=tt;for(let ae=0;ae<k.textures.length;ae++){let ce=ht.get(k.textures[ae]);Y.framebufferTextureLayer(Y.FRAMEBUFFER,Y.COLOR_ATTACHMENT0+ae,ce.__webglTexture,lt,zt)}}else if(k!==null&&lt!==0){let zt=ht.get(k.texture);Y.framebufferTexture2D(Y.FRAMEBUFFER,Y.COLOR_ATTACHMENT0,Y.TEXTURE_2D,zt.__webglTexture,lt)}P=-1},this.readRenderTargetPixels=function(k,tt,lt,it,et,Tt,Ut,qt=0){if(!(k&&k.isWebGLRenderTarget)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");return}let zt=ht.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Ut!==void 0&&(zt=zt[Ut]),zt){Vt.bindFramebuffer(Y.FRAMEBUFFER,zt);try{let ae=k.textures[qt],ce=ae.format,re=ae.type;if(!Zt.textureFormatReadable(ce)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in RGBA or implementation defined format.");return}if(!Zt.textureTypeReadable(re)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in UnsignedByteType or implementation defined type.");return}tt>=0&&tt<=k.width-it&&lt>=0&&lt<=k.height-et&&(k.textures.length>1&&Y.readBuffer(Y.COLOR_ATTACHMENT0+qt),Y.readPixels(tt,lt,it,et,Qt.convert(ce),Qt.convert(re),Tt))}finally{let ae=I!==null?ht.get(I).__webglFramebuffer:null;Vt.bindFramebuffer(Y.FRAMEBUFFER,ae)}}},this.readRenderTargetPixelsAsync=async function(k,tt,lt,it,et,Tt,Ut,qt=0){if(!(k&&k.isWebGLRenderTarget))throw new Error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");let zt=ht.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Ut!==void 0&&(zt=zt[Ut]),zt)if(tt>=0&&tt<=k.width-it&&lt>=0&&lt<=k.height-et){Vt.bindFramebuffer(Y.FRAMEBUFFER,zt);let ae=k.textures[qt],ce=ae.format,re=ae.type;if(!Zt.textureFormatReadable(ce))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in RGBA or implementation defined format.");if(!Zt.textureTypeReadable(re))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in UnsignedByteType or implementation defined type.");let de=Y.createBuffer();Y.bindBuffer(Y.PIXEL_PACK_BUFFER,de),Y.bufferData(Y.PIXEL_PACK_BUFFER,Tt.byteLength,Y.STREAM_READ),k.textures.length>1&&Y.readBuffer(Y.COLOR_ATTACHMENT0+qt),Y.readPixels(tt,lt,it,et,Qt.convert(ce),Qt.convert(re),0);let Ce=I!==null?ht.get(I).__webglFramebuffer:null;Vt.bindFramebuffer(Y.FRAMEBUFFER,Ce);let Yt=Y.fenceSync(Y.SYNC_GPU_COMMANDS_COMPLETE,0);return Y.flush(),await Vm(Y,Yt,4),Y.bindBuffer(Y.PIXEL_PACK_BUFFER,de),Y.getBufferSubData(Y.PIXEL_PACK_BUFFER,0,Tt),Y.deleteBuffer(de),Y.deleteSync(Yt),Tt}else throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: requested read bounds are out of range.")},this.copyFramebufferToTexture=function(k,tt=null,lt=0){let it=Math.pow(2,-lt),et=Math.floor(k.image.width*it),Tt=Math.floor(k.image.height*it),Ut=tt!==null?tt.x:0,qt=tt!==null?tt.y:0;Dt.setTexture2D(k,0),Y.copyTexSubImage2D(Y.TEXTURE_2D,lt,0,0,Ut,qt,et,Tt),Vt.unbindTexture()};let Na=Y.createFramebuffer(),Ah=Y.createFramebuffer();this.copyTextureToTexture=function(k,tt,lt=null,it=null,et=0,Tt=null){Tt===null&&(et!==0?(Js("WebGLRenderer: copyTextureToTexture function signature has changed to support src and dst mipmap levels."),Tt=et,et=0):Tt=0);let Ut,qt,zt,ae,ce,re,de,Ce,Yt,Ue=k.isCompressedTexture?k.mipmaps[Tt]:k.image;if(lt!==null)Ut=lt.max.x-lt.min.x,qt=lt.max.y-lt.min.y,zt=lt.isBox3?lt.max.z-lt.min.z:1,ae=lt.min.x,ce=lt.min.y,re=lt.isBox3?lt.min.z:0;else{let be=Math.pow(2,-et);Ut=Math.floor(Ue.width*be),qt=Math.floor(Ue.height*be),k.isDataArrayTexture?zt=Ue.depth:k.isData3DTexture?zt=Math.floor(Ue.depth*be):zt=1,ae=0,ce=0,re=0}it!==null?(de=it.x,Ce=it.y,Yt=it.z):(de=0,Ce=0,Yt=0);let Pe=Qt.convert(tt.format),oe=Qt.convert(tt.type),Ne;tt.isData3DTexture?(Dt.setTexture3D(tt,0),Ne=Y.TEXTURE_3D):tt.isDataArrayTexture||tt.isCompressedArrayTexture?(Dt.setTexture2DArray(tt,0),Ne=Y.TEXTURE_2D_ARRAY):(Dt.setTexture2D(tt,0),Ne=Y.TEXTURE_2D),Y.pixelStorei(Y.UNPACK_FLIP_Y_WEBGL,tt.flipY),Y.pixelStorei(Y.UNPACK_PREMULTIPLY_ALPHA_WEBGL,tt.premultiplyAlpha),Y.pixelStorei(Y.UNPACK_ALIGNMENT,tt.unpackAlignment);let Ee=Y.getParameter(Y.UNPACK_ROW_LENGTH),dn=Y.getParameter(Y.UNPACK_IMAGE_HEIGHT),dr=Y.getParameter(Y.UNPACK_SKIP_PIXELS),rn=Y.getParameter(Y.UNPACK_SKIP_ROWS),Vr=Y.getParameter(Y.UNPACK_SKIP_IMAGES);Y.pixelStorei(Y.UNPACK_ROW_LENGTH,Ue.width),Y.pixelStorei(Y.UNPACK_IMAGE_HEIGHT,Ue.height),Y.pixelStorei(Y.UNPACK_SKIP_PIXELS,ae),Y.pixelStorei(Y.UNPACK_SKIP_ROWS,ce),Y.pixelStorei(Y.UNPACK_SKIP_IMAGES,re);let Oe=k.isDataArrayTexture||k.isData3DTexture,D=tt.isDataArrayTexture||tt.isData3DTexture;if(k.isDepthTexture){let be=ht.get(k),sn=ht.get(tt),We=ht.get(be.__renderTarget),Pi=ht.get(sn.__renderTarget);Vt.bindFramebuffer(Y.READ_FRAMEBUFFER,We.__webglFramebuffer),Vt.bindFramebuffer(Y.DRAW_FRAMEBUFFER,Pi.__webglFramebuffer);for(let Ji=0;Ji<zt;Ji++)Oe&&(Y.framebufferTextureLayer(Y.READ_FRAMEBUFFER,Y.COLOR_ATTACHMENT0,ht.get(k).__webglTexture,et,re+Ji),Y.framebufferTextureLayer(Y.DRAW_FRAMEBUFFER,Y.COLOR_ATTACHMENT0,ht.get(tt).__webglTexture,Tt,Yt+Ji)),Y.blitFramebuffer(ae,ce,Ut,qt,de,Ce,Ut,qt,Y.DEPTH_BUFFER_BIT,Y.NEAREST);Vt.bindFramebuffer(Y.READ_FRAMEBUFFER,null),Vt.bindFramebuffer(Y.DRAW_FRAMEBUFFER,null)}else if(et!==0||k.isRenderTargetTexture||ht.has(k)){let be=ht.get(k),sn=ht.get(tt);Vt.bindFramebuffer(Y.READ_FRAMEBUFFER,Na),Vt.bindFramebuffer(Y.DRAW_FRAMEBUFFER,Ah);for(let We=0;We<zt;We++)Oe?Y.framebufferTextureLayer(Y.READ_FRAMEBUFFER,Y.COLOR_ATTACHMENT0,be.__webglTexture,et,re+We):Y.framebufferTexture2D(Y.READ_FRAMEBUFFER,Y.COLOR_ATTACHMENT0,Y.TEXTURE_2D,be.__webglTexture,et),D?Y.framebufferTextureLayer(Y.DRAW_FRAMEBUFFER,Y.COLOR_ATTACHMENT0,sn.__webglTexture,Tt,Yt+We):Y.framebufferTexture2D(Y.DRAW_FRAMEBUFFER,Y.COLOR_ATTACHMENT0,Y.TEXTURE_2D,sn.__webglTexture,Tt),et!==0?Y.blitFramebuffer(ae,ce,Ut,qt,de,Ce,Ut,qt,Y.COLOR_BUFFER_BIT,Y.NEAREST):D?Y.copyTexSubImage3D(Ne,Tt,de,Ce,Yt+We,ae,ce,Ut,qt):Y.copyTexSubImage2D(Ne,Tt,de,Ce,ae,ce,Ut,qt);Vt.bindFramebuffer(Y.READ_FRAMEBUFFER,null),Vt.bindFramebuffer(Y.DRAW_FRAMEBUFFER,null)}else D?k.isDataTexture||k.isData3DTexture?Y.texSubImage3D(Ne,Tt,de,Ce,Yt,Ut,qt,zt,Pe,oe,Ue.data):tt.isCompressedArrayTexture?Y.compressedTexSubImage3D(Ne,Tt,de,Ce,Yt,Ut,qt,zt,Pe,Ue.data):Y.texSubImage3D(Ne,Tt,de,Ce,Yt,Ut,qt,zt,Pe,oe,Ue):k.isDataTexture?Y.texSubImage2D(Y.TEXTURE_2D,Tt,de,Ce,Ut,qt,Pe,oe,Ue.data):k.isCompressedTexture?Y.compressedTexSubImage2D(Y.TEXTURE_2D,Tt,de,Ce,Ue.width,Ue.height,Pe,Ue.data):Y.texSubImage2D(Y.TEXTURE_2D,Tt,de,Ce,Ut,qt,Pe,oe,Ue);Y.pixelStorei(Y.UNPACK_ROW_LENGTH,Ee),Y.pixelStorei(Y.UNPACK_IMAGE_HEIGHT,dn),Y.pixelStorei(Y.UNPACK_SKIP_PIXELS,dr),Y.pixelStorei(Y.UNPACK_SKIP_ROWS,rn),Y.pixelStorei(Y.UNPACK_SKIP_IMAGES,Vr),Tt===0&&tt.generateMipmaps&&Y.generateMipmap(Ne),Vt.unbindTexture()},this.initRenderTarget=function(k){ht.get(k).__webglFramebuffer===void 0&&Dt.setupRenderTarget(k)},this.initTexture=function(k){k.isCubeTexture?Dt.setTextureCube(k,0):k.isData3DTexture?Dt.setTexture3D(k,0):k.isDataArrayTexture||k.isCompressedArrayTexture?Dt.setTexture2DArray(k,0):Dt.setTexture2D(k,0),Vt.unbindTexture()},this.resetState=function(){R=0,N=0,I=null,Vt.reset(),Ot.reset()},typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}get coordinateSystem(){return bi}get outputColorSpace(){return this._outputColorSpace}set outputColorSpace(t){this._outputColorSpace=t;let e=this.getContext();e.drawingBufferColorSpace=Te._getDrawingBufferColorSpace(t),e.unpackColorSpace=Te._getUnpackColorSpace()}};var{abs:Aa,floor:Ca,min:fh,max:xg,sin:pE,cos:mE}=Math,Uf=Object.freeze({start:6,run:.32,rise:.165,count:216,extent:160});function bg(i){let{start:t,run:e,rise:n,count:r}=Uf;return i<t?0:n*fh(r,1+Ca((i-t)/e+1e-10))}var Dr=.125,ho=-12,dh=84,uo=-9,ph=9,ai=1+(dh-ho)/Dr,hh=1+(ph-uo)/Dr,Yn,Lf=i=>(i=fh(1,xg(0,i)),i*i*(3-2*i));function uh(i,t,e){let n=Math.imul(i,374761393)+Math.imul(t,668265263)+e*31;return n=Math.imul(n^n>>>13,1274126177),((n^n>>>16)>>>0)/4294967296}function mh(i,t){let e=Ca(t/.75),n=i+(e&1)*.5,r=Ca(n),s=n-r-.5,a=(t/.75-e-.5)*.75,l=uh(r,e,5),u=uh(r,e,1),h=fh(.5-Aa(s),.375-Aa(a));return{row:e,col:r,s,t:a,wear:l,shade:u,lip:h}}function gE(){Yn=new Float32Array(ai*hh);for(let t=0;t<hh;t++)for(let e=0;e<ai;e++){let n=ho+e*Dr,r=uo+t*Dr,{s,t:a,wear:l,shade:u,col:h,row:d,lip:f}=mh(n,r),m=uh(h,d,17)-.5,g=uh(h,d,88)-.5,x=l<.09?-.17:l>.91?.158:.012+.13*(u-.5),b=x+.089*(m*s+g*a)-.052*(s*s+a*a),y=Lf((xg(Aa(n),Aa(r))-3.55)/1.9)*Lf(fh(n-ho,dh-n,r-uo,ph-r)),_=.047*pE(1.7*n-.71*r)*mE(1.35*r+.18*n),E=Lf(f/(Aa(x)>.1?.375:.25));Yn[t*ai+e]=y*(_-.015+(b+.015)*E)}function i(t,e,n){let r=Yn[t],s=Yn[e],a=Yn[n],l=r-s,u=a-s,h=l*l+u*u,d=.79*Dr;if(h<=d*d)return;let f=d/Math.sqrt(h),m=(r+s+a)*(1-f)/3;Yn[t]=m+r*f,Yn[e]=m+s*f,Yn[n]=m+a*f}for(let t=0;t<4;t++)for(let e=0;e<hh-1;e++)for(let n=0;n<ai-1;n++){let r=e*ai+n;i(r,r+1,r+ai+1),i(r,r+ai,r+ai+1)}}function Sg(i,t){if(i<=ho||i>=dh||t<=uo||t>=ph)return 0;Yn||gE();let e=(i-ho)/Dr,n=(t-uo)/Dr,r=Ca(e),s=Ca(n),a=e-r,l=n-s,u=s*ai+r,h=Yn[u],d=Yn[u+ai+1];return a>=l?h*(1-a)+Yn[u+1]*(a-l)+d*l:h*(1-l)+Yn[u+ai]*(l-a)+d*a}var Mg=Object.freeze({step:Dr,x0:ho,x1:dh,y0:uo,y1:ph,nx:ai,ny:hh});var{sin:Fr,cos:Lr,min:_E,max:vE,abs:wg,sign:yE}=Math,xE=(i,t,e,n,r,s,a)=>({kind:"solid",x:i,y:t,z:e,rx:n,ry:r,h:s,part:a});function Ra(i,t,e){if(i==="village")for(let n=-8;n<14;n++)for(let r of[-1,1])e(n*6.73,r*(26+Fr(n*7)*1.5),0,6.3+Lr(n*3.7),n%3===0?1:0),n%3!==0&&e(n*6.9,r*32.8,0,8.4,3);if(i==="track")for(let n=-10;n<26;n++)e(n*4.1,46.5+.4*Fr(4*n),0,3.3+.9*Lr(17*n),n%2?0:3);if(["pavers","steps","slalom"].includes(i))for(let n=-8;n<16;n++)for(let r of[-1,1]){let s=n*5.55,a=r*(18+2*Fr(n));e(s,a,t(s,a),5+1.6*Lr(n),n%2?1:3)}}function Nf(i,t,e){if(i==="ridge")for(let n of[-1,1])for(let r=-18;r<=27;r++){let s=r*3.1+1.08*Lr(r*6.53),a=n*(18+4*Fr(r*134+n));e(s,a,t(s,a),7+2.6*Fr(7*r+n))}}function Of(i,t,e){if(i==="valley")for(let n of[-1,1])for(let r=-6;r<=11;r++){let s=r*8.8+1.1+Fr(98*r),a=n*(18+2*Lr(73*r+n));e(s,a,t(s,a)-1,5.9+.9*Fr(r),4.5,10.5+3.5*Lr(67*r+n)),r%2===0&&e(s,a+n*5,2,4,4,14.5+3.5*Lr(15*r+n))}}function kf(i,t,e){if(!(i!=="valley"&&i!=="ridge"))for(let n of[-1,1])for(let r=-7;r<=13;r++){let s=r*6.36+1.13*Fr(17*r+n),a=n*(7.6+.91*Lr(31*r+n));e(s,a,t(s,a),1.44,.91,.32)}}function Bf(i,t){if(i.key==="ridge")for(let e of[-1,1])for(let n=-2;n<=6;n++){let r=n*12,s=e*5.55,a=i.height(r,s);i.obstacles.some(l=>wg(l.x-r)<l.rx&&wg(l.y-s)<l.ry)||t(r,s,a)}}var zf=33;function Eg(i){let{key:t,height:e,obstacles:n}=i,r=[],s=(...u)=>r.push(xE(...u));function a(u,h,d,f){let m=f/5.4;s(u+.23*m,h,d+1.65*m,2.32*m,2.42*m,4.68*m,"canopy")}function l(u,h,d,f){let m=f/5.4;s(u+.23*m,h,d,2.32*m,2.42*m,6.33*m,"grove")}for(let u of n){let{x:h,y:d,z:f,kind:m,h:g}=u,x=yE(d);switch(m){case"tree":a(h,d,f,g);break;case"pine":s(h,d,f+g*.145,g*.246,g*.246,g*.87,"needles");break;case"lamp":t==="crossing"?s(h,d,g-.54,.67,.2,.54,"lamp head"):s(h,d-x*1.05,g-.08,.18,1.11,.66,"lamp arm");break;case"house":s(h,d-x*4.99,f,1.06,.53,3.06,"porch");break;case"rail":{let b=f,y=f;for(let _=-7;_<=7;_++){let E=e(h+_*1.065,d);b=_E(b,E),y=vE(y,E)}u.z=b-.04,u.h=y+.95-u.z;break}case"crag":{u.z=f-2,u.h=g+2;break}}}if(Ra(t,e,l),Nf(t,e,(u,h,d,f)=>s(u,h,d,f*.246,f*.246,f*1.015,"forest pine")),Of(t,e,(u,h,d,f,m,g)=>s(u,h,d-2,f,m,g+2,"outcrop")),kf(t,e,(u,h,d,f,m,g)=>s(u,h,d-.32,f,m,g+.32,"scree")),Bf(i,(u,h,d)=>s(u,h,d,.066,.066,.86,"post")),t==="track"){let u=zf;s(28.5,21.75+u,0,76,4.9,5.01,"grandstand"),s(28.5,21.18+u,4.9,76,5.5,3.62,"stadium roof");for(let h=-10;h<26;h++)h%3||s(h*4.1+.18,10.5+u,0,.39,.72,.99,"hurdle");for(let h=-1;h<=2;h++){let d=h*40+15;s(d,28+u,0,.145,.145,14.2,"tower"),s(d,28+u,13.93,1.63,.2,1.13,"floodlights")}}return n.concat(r)}var{min:Tg,max:Vf,abs:Ag,sin:Hf,cos:bE,floor:oR}=Math;function Cg(i,t,e){let{start:n,run:r,rise:s,count:a}=t,l=[],u=[],h=[],d=[],f=new $t;function m(S,A,R,N,I=1){let P=l.length/3;f.set(A).multiplyScalar(I);for(let C=0;C<4;C++){let[z,L,X]=S[C];l.push(z,L,X),u.push(f.r,f.g,f.b),h.push(L*.44,(C===0||C===3?R:N)*.44)}d.push(P,P+1,P+2,P,P+2,P+3)}let g=(S,A,R,N,I,P,C)=>m([[S,N,R],[A,N,R],[A,I,R],[S,I,R]],P,S,A,C),x=(S,A,R,N,I,P)=>m([[S,R,A-s],[S,R,A],[S,N,A],[S,N,A-s]],I,A-s,A,P),b=9,y=t.extent,_=t.extent;g(-160,n,0,-b,b,11843507);for(let S of[-1,1]){let A=S<0?-y:b,R=S<0?-b:y;g(-160,n,0,A,R,9017704)}for(let S=0;S<a;S++){let A=n+r*S,R=(S+1)*s,N=S===a-1?_:n+(S+1)*r,I=.975+.04*i.rng();for(let P of[-1,1]){let C=P<0?-y:b,z=P<0?-b:y;g(A,N,R,C,z,9280360,I),x(A,R,C,z,6446662,I)}x(A,R,-b,b,8751493,I),g(A,A+.027,R,-b,b,S%12===0?15312181:14802893),g(A+.027,A+.036,R,-b,b,6580585),g(A+.036,A+.056,R,-b,b,12895933),g(A+.056,A+.064,R,-b,b,7633272);for(let P=0;P<8;P++){let C=-b+P*2.25;g(A+.064,N,R,C,C+.009,7830904),g(A+.064,N,R,C+.009,C+2.25,12566969,I+.043*(i.rng()-.5))}}let E=new Be;E.setAttribute("position",new ue(l,3)),E.setAttribute("uv",new ue(h,2)),E.setAttribute("color",new ue(u,3)),E.setIndex(d),E.computeVertexNormals();let w=new Ie(E,new yn({map:e,vertexColors:!0}));w.name="Stone stairway",w.receiveShadow=!0,i.root.add(w)}function SE(i){let n=new Uint8Array(393216);for(let s=0;s<384;s++)for(let a=0;a<256;a++){let l=(a+.5)/256,u=1.5*(s+.5)/384,{s:h,t:d}=mh(l,u),f=.088+.012*Hf(33*l+22*u),m=Ag(h)-.5+f,g=Ag(d)-.375+f,x=f-Math.hypot(Vf(0,m),Vf(0,g))-Tg(Vf(m,g),0)+.005*Hf(68*l+17*u)+.003*bE(47*u-30*l),b=(i()-.5)*24+4*Hf(40*l+67*u),y=x<.012?75+b:x<.029?174+b:x<.05?239+b:220+b,_=(s*256+a)*4;n[_]=n[_+1]=n[_+2]=Tg(255,y),n[_+3]=255}let r=new Cr(n,256,384,xn);return r.wrapS=r.wrapT=Tr,r.generateMipmaps=!0,r.magFilter=Tn,r.minFilter=oi,r.anisotropy=4,r.needsUpdate=!0,r}function Rg(i,{height:t,paving:e}){let{step:n,x0:r,y0:s,x1:a,y1:l,nx:u,ny:h}=e,d=new Be,f=new Float32Array(u*h*3),m=new Float32Array(f.length),g=new Float32Array(u*h*2),x=[],b=new $t,y=new $t(13677202),_=new $t(8689049),E=new $t(6575688);for(let R=0;R<h;R++)for(let N=0;N<u;N++){let I=N+R*u,P=r+N*n,C=s+R*n,z=t(P,C),{wear:L,shade:X,lip:B}=mh(P,C);b.copy(_).lerp(y,X),L<.09&&z<-.04&&b.lerp(E,.75);let q=B<.05?.69:1;b.multiplyScalar(q*(1+z*1.37+(.5-i.rng())*.085)),m[3*I]=b.r,m[3*I+1]=b.g,m[3*I+2]=b.b,f[3*I]=P,f[3*I+1]=C,f[3*I+2]=z,g[2*I]=P,g[2*I+1]=C/1.5,N<u-1&&R<h-1&&x.push(I,I+1,I+u+1,I,I+u+1,I+u)}d.setAttribute("position",new en(f,3)),d.setAttribute("color",new en(m,3)),d.setAttribute("uv",new en(g,2)),d.setIndex(x),d.computeVertexNormals();let w=new Ie(d,new yn({map:SE(i.rng),vertexColors:!0}));w.name="Weathered cobbles",w.receiveShadow=!0,i.root.add(w);let S=new yn({color:8886374});function A(R,N,I,P){let C=new Ie(new Ti(I,P),S);C.position.set(R,N,0),C.receiveShadow=!0,i.root.add(C)}A((r-150)/2,0,150+r,300),A((a+150)/2,0,150-a,300);for(let R of[-1,1])A((r+a)/2,R*(150+l)/2,a-r,150-l)}var{PI:po,sin:Ur,cos:Pa,min:Gf,max:Wf,floor:Ig,abs:gh,exp:ME}=Math,fo=(...i)=>new K(...i),Pg=(...i)=>new Le(...i);function Ia(i=9837){return()=>(i=Math.imul(i,1664525)+1013904223>>>0,i/4294967296)}function Xf(i,t=192){let e=new Uint8Array(t*t*4);for(let r=0;r<e.length;r+=4){let s=229+51*(i()-.5);e[r]=e[r+1]=e[r+2]=s,e[r+3]=255}let n=new Cr(e,t,t,xn);return n.needsUpdate=!0,n.wrapS=n.wrapT=Tr,n.generateMipmaps=!0,n.anisotropy=4,n.magFilter=Tn,n.minFilter=oi,n}function Dg(i,t){let e=Ia(),n=new $t,r=new si,s=fo(),a=fo(),l=fo(0,0,1),u=new Map,h=Pg(),d=new Cn,f={box:()=>new Ar,rod:()=>new ls(.5,.5,1,10).rotateX(po/2),taper:()=>new ls(.16,.5,1,7).rotateX(po/2),ball:()=>new ua(.5),crown:()=>new fa(.5,1),cone:()=>new la(.5,1,8).rotateX(po/2)};function m(A,R,N,I,P,C,z,L,X,B=!0){let q=A+(B?"":"0");u.has(q)||u.set(q,{shape:f[A](),casts:B,items:[]}),typeof X=="number"?r.setFromAxisAngle(l,X):X?.isQuaternion?r.copy(X):X?r.setFromEuler(d.set(...X)):r.identity(),h.compose(a.set(R,N,I),r,s.set(P,C,z)),u.get(q).items.push([h.clone(),n.set(L).clone()])}function g(){let A=new yn({side:Mi});for(let[R,{shape:N,casts:I,items:P}]of u){let C=new sa(N,A,P.length);P.forEach(([z,L],X)=>{C.setMatrixAt(X,z),C.setColorAt(X,L)}),C.name=R,C.receiveShadow=!0,C.castShadow=I,i.add(C)}u.clear()}function x(...A){m("box",...A)}function b(A,R,N,I,P,C,z,L=!0){m("rod",A,R,N,2*I,2*I,P,C,z,L)}function y(A,R,N,I,P=!0){let C=fo(...R).sub(fo(...A)),z=C.length(),L=new si().setFromUnitVectors(l,C.normalize());b((A[0]+R[0])/2,(A[1]+R[1])/2,(A[2]+R[2])/2,N,z,I,L,P)}function _(A,R,N,I=5.4,P=0){let C=I/5.4,z=[7508806,7504959,10268226,7576930][P%4],L=new $t(z);b(A,R,N+1.55*C,.15*C,3.1*C,6704441);for(let X=0;X<4;X++){let B=X*po*2/3,q=(X===3?0:.93)*C,W=(2.5+e()*.7)*C,$=A+Pa(B)*q,G=R+Ur(B)*q,j=N+(X===3?4.6:3.37+e()*.25)*C;X<3&&y([A,R,N+1.85*C],[$,G,j],.089*C,7821119),m("ball",$,G,j,W,W,W*1.07,L.clone().multiplyScalar(X===3?1.32:.84+X*.12),B)}}let E=[];function w(A,R,N,I,P,C,z=[0,0,0],L="#fff",X="#11404a"){E.push({text:A,x:R,y:N,z:I,w:P,h:C,rotation:z,fg:L,bg:X})}function S(){if(!E.length||typeof document>"u")return;let A=new Map;for(let $ of E){let G=[$.text,$.fg,$.bg].join("|");A.has(G)||A.set(G,A.size),$.i=A.get(G)}let R=8,N=192,I=Math.ceil(A.size/R),P=document.createElement("canvas");P.width=R*N,P.height=I*N;let C=P.getContext("2d"),z=[],L=[],X=[];E.forEach(({text:$,x:G,y:j,z:nt,w:_t,h:Ft,rotation:Ht,fg:Kt,bg:ee,i:at},ot)=>{let xt=at%R,It=Ig(at/R),At=Math.round(N*.07);C.fillStyle=ee,C.fillRect(xt*N,It*N,N,N),C.fillStyle=Kt,C.font="bold 130px Arial,sans-serif",C.textAlign="center",C.textBaseline="middle",C.fillText($,N*(xt+.5),N*(It+.55),N-2*At);let ft=Pg().makeRotationFromEuler(new Cn(...Ht));for(let[Y,he]of[[0,0],[1,0],[1,1],[0,1]]){let Gt=fo((Y-.5)*_t,(he-.5)*Ft,0).applyMatrix4(ft);z.push(Gt.x+G,Gt.y+j,Gt.z+nt),L.push((xt+.006+Y*.988)/R,1-(It+.994-he*.988)/I)}let Pt=ot*4;X.push(Pt,Pt+1,Pt+2,Pt,Pt+2,Pt+3)});let B=new Be;B.setAttribute("position",new ue(z,3)),B.setAttribute("uv",new ue(L,2)),B.setIndex(X);let q=new oa(P);q.colorSpace=wn,q.anisotropy=4;let W=new wi({map:q,side:Rn,transparent:!0,alphaTest:.2});i.add(new Ie(B,W))}return{root:i,key:t,rng:e,instance:m,box:x,rod:b,line:y,tree:_,flush:()=>{g(),S()},sign:w}}function Fg(i,t,e,n){let r=e==="empty",s=e==="valley",a=e==="ridge",l=r?14277855:s?15917512:a?13952236:14412270;i.background=new $t(l),i.fog=new ia(l,s?.021:a?.012:.017);let u=new ma(16186367,s?14592892:12826782,1.49);u.position.set(0,0,1);let h=new _a(16773596,2.01),d=globalThis.matchMedia?.("(pointer: coarse)").matches?1024:1536;h.castShadow=!0,h.shadow.mapSize.set(d,d),Object.assign(h.shadow.camera,{left:-14,right:14,top:14,bottom:-14,near:.5,far:48}),h.shadow.camera.updateProjectionMatrix(),h.shadow.bias=-19e-5,h.shadow.normalBias=.012,t.add(h,h.target,u);let f=new Si;if(t.add(f),r)return h.color.set(16777215),u.color.set(16777215),u.groundColor.set(14277081),{sun:h,horizon:f};let m=new da(142,40,24).rotateX(po/2),g=[],x=m.attributes.position;for(let y=0;y<x.count;y++){let _=new $t(l).lerp(new $t(s?6526901:6593475),Gf(1,Wf(0,x.getZ(y)/75)));g.push(_.r,_.g,_.b)}m.setAttribute("color",new ue(g,3)),f.add(new Ie(m,new wi({side:fn,fog:!1,vertexColors:!0,depthWrite:!1})));let b=Ia(97);for(let y=0;y<2;y++){let _=[],E=[],w=[],A=(e==="crossing"||e==="steps"?125:82)-19*y,R=new $t(s?11434843:a?5798022:5666907);for(let I=0;I<232;I++){let P=I*2*po/232,C=A+b()*6,z=(1.6+.45*Ur(5*P)+.26*Pa(9*P)+.21*Ur(18*P)+.18*b())*(a?16:s?9:4)*(1-y*.43);for(let L=0;L<4;L++){let X=L===0?-7:L===1?z*.56:L===2?z*.83:z,B=C*(.72+L*.09);_.push(B*Pa(P),B*Ur(P),X);let q=(a&&X>23?new $t(15529462):R.clone()).multiplyScalar(.8+.12*L+b()*.15);E.push(q.r,q.g,q.b)}for(let L=0;L<3;L++){let X=I*4+L,B=(I+1)%232*4+L;w.push(X,B,B+1,X,B+1,X+1)}}let N=new Be;N.setAttribute("position",new ue(_,3)),N.setAttribute("color",new ue(E,3)),N.setIndex(w),f.add(new Ie(N,new wi({vertexColors:!0,side:Rn})))}return{sun:h,horizon:f}}function Lg(i,t){let{key:e,height:n,flat:r}=t;if(e==="empty"){let E=new Ie(new Ti(4200,4200),new yn({color:11908533}));return E.name="Empty plane",E.receiveShadow=!0,i.root.add(E),E}if(t.stairs)return Cg(i,t.stairs,Xf(i.rng));if(t.paving)return Rg(i,t);let s=e==="valley",a=e==="ridge",l=Ia(7783),u=new $t(s?14266496:a?9807454:8167777),h=new $t(s?9986883:10129783),d=r?300:180,f=r?96:720,m=r?96:160,g=new Ti(d,d,f,m),x=g.attributes.position,b=[];for(let E=0;E<x.count;E++){let w=x.getX(E),S=m*.5-Ig(E/(f+1)),A=r?x.getY(E):Math.sign(S)*(gh(S)<=40?gh(S)*.25:10+(gh(S)-40)*2);x.setY(E,A),g.attributes.uv.setY(E,.5+A/d);let R=n(w,A);x.setZ(E,R-(r?.025:0));let N=u.clone(),I=1+.039*Ur(.56*w-A)+.04*Pa(A*1.1+w*.07)+l()*.035;if(s||a){let P=gh(A-1.65*Ur(w*.14)),C=.23+.18*Ur(.71*w-.46*A)+.12*Ur(.83*A+.51*w)+l()*.108;a&&(C+=.36*ME(-.039*A*A)),s&&(C+=Wf(0,Gf(.5,(P-4.6)*.06))),N.lerp(h,Gf(1,Wf(0,C))),I+=.08*Pa(.12*w+.34*A)-l()*.085}N.multiplyScalar(I),b.push(N.r,N.g,N.b)}let y=Xf(l);y.repeat.set(d/5,d/5),g.setAttribute("color",new ue(b,3)),g.computeVertexNormals();let _=new Ie(g,new yn({vertexColors:!0,map:y}));_.receiveShadow=!0,i.root.add(_)}function Nr(i,t,e,n,r,s,a,l=4){let u=Xf(i.rng,256);u.repeat.set(r/l,s/l);let h=new Ie(new Ti(r,s),new yn({color:a,map:u}));h.position.set(t,e,n),h.receiveShadow=!0,i.root.add(h)}var{PI:mo,sin:wE}=Math,Ze=15657436,vh=2312531,vs=8688020,ji=3686211,_h=4020834,EE=14842416;function Ug(i,t){let{box:e,tree:n,sign:r}=i,s=(a,l,u,h,d=Ze,f=.005)=>e(a,l,f,u,h,.002,d,0,!1);Nr(i,0,0,0,272,12,11554615);for(let a of[-1,1]){Nr(i,0,a*6.9,-.009,272,1.8,12237229);for(let l=-24;l<=48;l++)s(l*2.4,a*6.9,.022,1.76,8947326,-.006);s(0,a*5.93,272,.11,15460825)}for(let a=0;a<=8;a++)s(0,1.31*(a-4),272,.046);for(let a=0;a<8;a++){let l=(a-3.5)*1.31;r(String(8-a),-.68,l,.012,.75,.88,[0,0,-mo/2],"#fff7e2","rgba(0,0,0,0)");for(let u=-3;u<=10;u++)s(u*10+4,l+.63,.09,.21,(u+a)%3===0?14857534:6268851,.009)}for(let a of[-10,0,.24,50,100])s(a,0,.07,10.52);for(let a=-4;a<=12;a++){let l=a*10;s(l,5.63,1.33,.51,vh,.009),r(l+" m",l,5.63,.013,1.14,.41,[0,0,0])}Ra(t.key,t.height,n),TE(i)}function TE(i){let t=zf,e=(l,u,...h)=>i.box(l,u+t,...h),n=(l,u,...h)=>i.rod(l,u+t,...h),r=(l,u,h,...d)=>i.sign(l,u,h+t,...d),s=([l,u,h])=>[l,u+t,h],a=(l,u,...h)=>i.line(s(l),s(u),...h);for(let l=-2;l<=5;l++){let u=l*19;e(u,24,1.6,18.9,3.3,3.2,6847613),e(u,17.15,.46,18.95,.42,.96,4875105),e(u,16.92,.74,18.99,.08,.07,14201694);for(let h=0;h<8;h++){let d=17.9+h*.85,f=1.01+h*.49;e(u,d,f-.42,18.9,.91,.88,8557460);for(let m of[-1,1])for(let g=0;g<3;g++){let x=u+m*(1.83+g*2.53),b=[3038308,2578270,3699831,10138285][(g+((l+h)%4===0?2:h))%4];e(x,d,f+.12,2.43,.54,.16,b),e(x,d+.27,f+.32,2.43,.1,.43,b)}}for(let h of[-1,1]){let d=u+h*8.7;n(d,24,4,.13,8,4346457),a([d,23.68,5],[d,18,8.08],.076,vs),a([d,23.68,5],[d,23.68,7.64],.092,vs)}e(u,21.2,7.95,18.84,10.8,.22,11646126,[-.067,0,0]),e(u,15.84,8.27,18.9,.16,.39,3166557),e(u,15.78,8.46,18.98,.15,.072,15454088),r(l%2?"OPILIO":"TRACK",u,16.9,.43,3.1,.47,[mo/2,0,0],"#eff5eb","#27494d")}for(let l=-10;l<26;l++){let u=l*4.1;if(l%3===0){let h=10.5;for(let d of[-1,1])e(u+.19,h+d*.67,.04,.72,.055,.066,ji),n(u,h+d*.67,.48,.021,.9,vs);e(u,h,.93,.05,1.43,.11,16053229);for(let d=-1;d<=1;d++)e(u-.002,h+d*.46,.93,.06,.21,.105,vh)}}for(let l=-1;l<=2;l++){let u=l*40+15;n(u,28,7.1,.14,14.2,vs);for(let h=0;h<2;h++)for(let d=-2;d<=2;d++)e(u+d*.66,28,14.2+h*.57,.6,.32,.54,5923686),e(u+d*.66,27.82,14.2+h*.57,.5,.03,.42,16248531)}}function AE(i,t){let{x:e,y:n,wall:r,roof:s}=t,a=Math.sign(n),{box:l,rod:u,line:h}=i;l(e,n,1.71,7.4,8.3,3.42,r),l(e,n,.24,7.5,8.4,.52,12102041),l(e,n,3.36,7.56,8.4,.17,Ze);for(let f=0;f<6;f++)l(e,n,3.5+f*.28,7.5-(f+.5)*1.18,8.24,.3,r);for(let f of[-1,1]){l(e+f*1.99,n,4.26,4.51,8.96,.18,s,[0,f*.45,0]),l(e+f*1.99,n-a*4.5,4.25,4.51,.13,.24,Ze,[0,f*.45,0]),l(e+f*3.97,n,3.29,.1,8.96,.13,Ze);for(let m of[-1,1]){let g=e+m*3.71;l(g,n+f*1.98,1.95,.1,1.7,1.53,Ze),l(g+m*.06,n+f*1.98,1.95,.051,1.53,1.33,_h),l(g+m*.09,n+f*1.98,1.95,.05,.067,1.37,Ze)}}let d=n-a*4.15;l(e,n,5.18,.2,9,.14,s),l(e-2.36,n+2,4.63,.78,.72,2.11,10776408),l(e-2.36,n+2,5.73,.88,.82,.14,ji);for(let f of[-1,1]){let m=e+f*2.1;l(m,d,1.87,1.89,.15,1.66,Ze),l(m,d-a*.098,1.89,1.69,.08,1.41,_h),l(m,d-a*.146,1.88,.058,.06,1.45,Ze),l(m,d-a*.151,1.88,1.72,.055,.058,Ze),l(m,d-a*.157,1.04,2,.31,.105,Ze)}l(e,d,1.33,1.26,.25,2.58,Ze),l(e,d-a*.136,1.3,1.09,.08,2.45,4677205),l(e,d-a*.186,1.93,.72,.05,.75,_h),l(e+.38,d-a*.2,1.16,.05,.065,.12,15186778),l(e,d-a*.52,.127,2,.99,.25,11906720),l(e,d-a*.57,2.87,2.12,1.55,.11,s,[a*.15,0,0]);for(let f of[-1,1])u(e+f*.91,d-a*.98,1.47,.052,2.8,Ze);l(e,d-a*1.8,.002,1.39,2.99,.002,14538953,0,!1)}function CE(i,t){let{x:e,y:n,rx:r,ry:s,h:a,paint:l}=t,{box:u,rod:h}=i,d=Math.sign(n);u(e,n,.57,4.23,1.76,.59,l),u(e-d*.12,n,.86,3.95,1.7,.18,l),u(e,n,1.116,2*r-.34,2*s-.18,.56,_h),u(e,n,a-.055,2*r,2*s,.11,l);for(let f of[-1,1]){let m=n+f*.785;for(let g of[-1,1]){let x=e+g*1.39;h(x,m,.34,.337,.156,2370093,[mo/2,0,0]),h(x,m+f*.082,.34,.18,.03,vs,[mo/2,0,0]),u(e+g*2.1,n+f*.58,.62,.11,.42,.22,g===d?16314305:12265243),u(e+g*(r-.17),m-f*.095,1.12,.1,.066,.59,l)}u(e-d*.21,m-f*.084,1.12,.105,.06,.56,ji),u(e-d*1.28,m-f*.084,1.12,.076,.06,.56,l),u(e,m-f*.108,a-.021,2*r-.37,.047,.04,ji),u(e+d*.8,m+f*.032,.97,.26,.14,.145,l),u(e+f*2.11,n,.39,.114,1.6,.132,ji)}u(e+d*2.125,n,.61,.065,.73,.16,ji),u(e+d*2.15,n,.52,.03,.4,.112,Ze)}function RE(i,t){let{x:e,y:n,shirt:r}=t,{instance:s,rod:a,line:l}=i,u=wE(e)>0?12155987:14921089;s("ball",e,n,1.665,.28,.27,.335,u),s("ball",e,n,1.773,.294,.276,.162,4797994),a(e,n,1.47,.073,.21,u),s("ball",e,n,1.176,.364,.51,.715,r);for(let h of[-1,1]){let d=[e,n+h*.1,.96],f=[e+.1*h+.08,n+h*.12,.535],m=[e+.22*h,n+h*.12,.119];l(d,f,.101,vh),l(f,m,.07,vh),s("ball",m[0]+.056,m[1],.099,.341,.16,.134,ji);let g=[e,n+h*.18,1.37],x=[e-.14*h,n+h*.255,1.08],b=[e-.28*h+.1,n+h*.26,.867];l(g,x,.077,r),l(x,b,.052,u),s("ball",...b,.11,.11,.152,u)}}function Ng(i,t){let{box:e,rod:n,line:r,sign:s,tree:a}=i,l=6844275,u=13814719;Nr(i,0,0,0,232,12.7,l);for(let d of[-60,-20,20,60])Nr(i,d,0,.002,10.5,151,l);let h=(d,f,m,g,x=Ze,b=.009)=>e(d,f,b,m,g,.002,x,0,!1);for(let d=-2;d<=2;d++){let f=d*40;for(let m of[-1,1]){h(f,.103*m,28,.094,15971656),h(f,4*m,28,.084),e(f,m*7.5,.003,29.25,2.14,.004,u,0,!1),e(f,m*6.39,.006,29.34,.218,.005,Ze,0,!1);for(let x=-7;x<=7;x++)h(f+x*2,m*7.5,.019,2.18,11643293,.008);let g=f+m*13.53;h(g-m*.84,-3*m,.27,5.92);for(let x=0;x<10;x++)h(g,-5.42+x*1.2,1.27,.49);h(f+20+.103*m,m*24,.094,32,15971656);for(let x=0;x<9;x++)h(f+20-4.66+x*1.16,m*7.28,.53,1.29)}}for(let d of t.obstacles){let{kind:f,x:m,y:g,h:x}=d;switch(f){case"house":AE(i,d);break;case"car":CE(i,d);break;case"tree":a(m,g,0,x,d.season);break;case"person":RE(i,d);break;case"lamp":n(m,g,x*.5,.089,x,ji),r([m,g,x],[m,g-Math.sign(g)*1.78,x+.52],.058,ji),e(m,g-Math.sign(g)*1.78,x+.49,.36,.75,.113,vs),e(m,g-Math.sign(g)*1.78,x+.42,.33,.72,.03,Ze);break;case"drum":Og(i,m,g,0,x,1);break}}Ra(t.key,t.height,a)}function Og(i,t,e,n,r,s){let{rod:a}=i;a(t,e,n+r/2,s*.95,r,EE);for(let l of[.27,.59,.85])a(t,e,n+r*l,s*.98,r*.098,Ze);for(let l of[.043,.965])a(t,e,n+r*l,s,r*.07,ji)}function kg(i,t){let{box:e,rod:n,tree:r,sign:s,line:a}=i,l=6911865;if(t.key==="slalom"){Nr(i,0,0,0,206,18.6,l);for(let u=-20;u<45;u++)e(u*2.5,0,.005,1.3,.055,.002,Ze,0,!1);for(let u of[-1,1])e(0,u*8.39,.005,200,.085,.002,Ze,0,!1)}for(let u of t.obstacles){let{x:h,y:d,z:f,h:m,kind:g}=u;if(g==="pylon")Og(i,h,d,0,m,.62),s(String(u.id),h,d-.622,1.157,.54,.44,[mo/2,0,0]);else if(g==="rail"){for(let x=-3;x<=3;x++){let b=h+x*2.13,y=t.height(b,d);n(b,d,y+.4,.082,.83,5135198);for(let _ of[.22,.75]){let E=b-1.065,w=b+1.065;a([E,d,t.height(E,d)+_],[w,d,t.height(w,d)+_],.045,vs)}}s(h+" m",h,d-.09,f+.65,1.25,.55,[mo/2,0,0])}}Ra(t.key,t.height,r)}function Bg(i,t,e=!1){let{rx:n,ry:r,z:s,x:a,y:l,h:u}=t,{rng:h,root:d}=i,f=new $t(e?13140821:8752007),m=[],g=[];function x(w,S,A,R){m.push(...w,...S,...A);for(let N=0;N<3;N++)g.push(f.r*R,f.g*R,f.b*R)}let b=[[-1,-1],[-.59,-1],[.17,-1],[.91,-1],[1,-1],[1,-.81],[1,.17],[1,.86],[1,1],[.72,1],[-.21,1],[-.83,1],[-1,1],[-1,.68],[-1,-.12],[-1,-.76]],y;for(let[w,S,A]of[[-.5,.04,.52],[.37,.01,.84],[.43,.052,.63],[.48,.017,.62],[.79,.008,.92],[.83,.032,.65],[.89,.009,.78],[1,0,1.02]]){let R=b.map(([N,I])=>{let P=w===1?1:1-S*(.48+h()*1.08);return[n*N*P,r*I*P,u*(w+(w===1?0:.03*(h()-.5)))]});if(y)for(let N=0;N<R.length;N++){let I=(N+1)%R.length,P=A*(.89+h()*.17);x(y[N],y[I],R[I],P),x(y[N],R[I],R[N],P*1.05)}y=R}for(let w=0;w<b.length;w++)x(y[w],y[(w+1)%b.length],[n*.26,-r*.38,u],1.09+h()*.085);let _=new Be;_.setAttribute("position",new ue(m,3)),_.setAttribute("color",new ue(g,3)),_.computeVertexNormals();let E=new Ie(_,new yn({vertexColors:!0}));E.position.set(a,l,s),E.name="Stone ledge",E.castShadow=E.receiveShadow=!0,d.add(E)}var{sin:qf,cos:$f,PI:xh,abs:Yf,min:jf,max:Hg,pow:Zf,floor:yh,sign:Gg}=Math,zg=(i,t=.69)=>Gg(i)*Zf(Yf(i),t);function PE(i,t){let{rng:e,root:n}=i,r=[],s=[],a=new $t;function l(d,f,m,g,x=1){r.push(...d,...f,...m),a.copy(g).multiplyScalar(x);for(let b=0;b<3;b++)s.push(a.r,a.g,a.b)}function u(d,f,m,g,x,b,y=!1,_={x:d,y:f,z:m,rx:g,ry:x,h:b}){let E=($,G)=>Yf($)<.8*G?$:Gg($)*G*(.8+.2*Math.tanh(5*(Yf($)/G-.8))),w=($,G,j)=>[_.x+E($-_.x,_.rx),_.y+E(G-_.y,_.ry),Hg(_.z-2,jf(_.z+_.h,j))],S=y?8:11,A=e()*.66-.33,R=$f(A),N=qf(A),I=.25+e()*.26,P=(e()-.5)*.135,C=.51+e()*.21,z=new $t(t?[12943701,13014899,12881769,11428160][yh(e()*4)]:[8751490,7700349,9997440][yh(e()*3)]),L=[];for(let $=0;$<S;$++){let G=($+.29*(e()-.5))*2*xh/S;L.push([zg($f(G),C)*g*(1+e()*.15),zg(qf(G),C)*x*(1+e()*.15),e()-.5])}let X=t?jf(y?5:9,2+yh(b*1.31)):1;function B($,G,j){return L.map(([nt,_t,Ft])=>{let Ht=nt*G+j*g,Kt=_t*G,ee=Ht*R-Kt*N,at=Ht*N+Kt*R;return w(d+ee,f+at,m+b*($+.06*Ft)+P*ee+.052*at)})}let q=B(-.42,1.12,0),W=[];for(let $=0;$<X;$++){let G=($+1)/X,j=1-G*G*G*I+(e()-.5)*.078,nt=(e()-.5)*.059;W.push([B(G-.09/X,j,nt),.84+e()*.24]),t?W.push([B(G-.033/X,j*.966,nt),1.06],[B(G,j*.944,nt),.66]):W.push([B(G,j*.77,nt),1.06])}for(let[$,G]of W){for(let j=0;j<S;j++){let nt=(j+1)%S,_t=G*(.94+e()*.103);l(q[j],q[nt],$[nt],z,_t),l(q[j],$[nt],$[j],z,_t*1.012)}q=$}for(let $=0;$<S;$++)l(q[$],q[($+1)%S],w(d,f,m+b),z,1.12)}function h(){let d=new Be;d.setAttribute("position",new ue(r,3)),d.setAttribute("color",new ue(s,3)),d.computeVertexNormals();let f=new Ie(d,new yn({vertexColors:!0}));f.castShadow=!0,f.receiveShadow=!0,f.name="Jointed outcrops",n.add(f)}return{rock:u,bake:h}}function Vg(i,t,e,n,r){let{instance:s,rod:a,rng:l}=i;a(t,e,n+r*.38,.031*r,r*.76,7362115);let u=new $t([3561539,3628620,4418390,5008719][yh(l()*4)]);for(let h=0;h<4;h++){let d=r*(.49-h*.081);s("cone",t,e,n+r*(.389+h*.149),d,d,r*(.48-.043*h),u.clone().multiplyScalar(.9+h*.105),l()*xh)}}function IE(i,t,e){let{rng:n,root:r}=i,s=[],a=[];for(let h of[-1,1])for(let d=0;d<(e?280:550);d++){let f=(n()-.36)*138,m=h*(3.8+Zf(n(),1.73)*11.5),g=new $t(e?[8557141,11442768,9338177][d%3]:[7637570,9411648,6649665][d%3]),x=t.height(f,m)-.035,b=(e?.13:.07)+n()*(e?.55:.25);for(let y=0;y<12;y++){let _=n()*xh*2,E=$f(_)*b,w=qf(_)*b,S=n()*.65,A=.5+n()*.45;s.push(f+S*E-w*.105,m+S*w+E*.105,x,f+S*E+w*.105,m+S*w-E*.105,x,f+E*(S+.29),m+w*(S+.29),x+A*b);for(let R of[.63,.59,1.68])a.push(g.r*R,g.g*R,g.b*R)}}let l=new Be;l.setAttribute("position",new ue(s,3)),l.setAttribute("color",new ue(a,3));let u=new Ie(l,new wi({side:Rn,vertexColors:!0}));u.name="Grass tufts",r.add(u)}function Wg(i,t){let{rng:e,instance:n,box:r,rod:s}=i,{obstacles:a,height:l}=t,u=t.key==="valley",{rock:h,bake:d}=PE(i,u);for(let f of a){let{kind:m,x:g,y:x,z:b,h:y,rx:_,ry:E}=f;if(m==="pine"&&Vg(i,g,x,b,y),m==="stone"&&Bg(i,f,u),m==="crag"){h(g,x,b,_,E,y,!1,f);for(let w=0;w<3;w++){let S=g+(e()-.5)*_*1.6,A=x+(e()-.5)*E*1.7;h(S,A,l(S,A),_*(.14+.27*e()),E*.38,y*(.26+e()*.43),!0,f)}}}Of(t.key,l,(...f)=>h(...f,!0)),Nf(t.key,l,(...f)=>Vg(i,...f)),kf(t.key,l,(f,m,g,x,b,y)=>{for(let _=0;_<18;_++){let E=.11+.42*Zf(e(),4),w=e()*xh*2,S=f+(e()*2-1)*(x-E),A=m+(e()*2-1)*(b-E),R=Hg(g-y+E*.5,jf(g+y-E*.5,l(S,A))),N=u?[10249543,13406294,14199928,11370071][_%4]:[9080704,8749687,11251876][_%3];n("ball",S,A,R,E*1.8,E*1.3,E,N,w,!1)}}),Bf(t,(f,m,g)=>{s(f,m,g+.375,.044,.75,8934968),s(f,m,g+.69,.05,.096,15847271),r(f,m,g+.803,.092,.092,.096,7356965)}),IE(i,t,u),d()}var{PI:Fa,sin:Xg,abs:DE}=Math,ci=6846848,Ri=2634811,Da=3560290,FE=2106923,$g=14828594,Or=16052446,_o=16364338,Yg=12368561,bh=2502709,qg=[12404027,4225936,15197656,3950926,13094353,2250104,14984761,8472135,7111538,10399413,3894369,15723747,5335420,11117461],La=3.46,LE=7.12,go=3,Sh=i=>LE+i*La+(i>=4?go:0),fr=(Sh(3)+Sh(4))*.5,Nn=(i,t,e,n,r,s,a=0,l=0)=>i.box(t,e,a+.003,n,r,.003,s,l,!1);function jg(i){let t=Ia(2122);for(let e=0;e<8;e++){let n=e<4?-1:1;for(let r of[-1,1]){let s=0;for(let a=0;a<9;a++){let l=a>=2&&a<8&&t()<.165,u=l?4.2:a?1.98+.41*t():2.27,h=l?1.22:a?.91+.12*t():1.01,d=a?r*(s+u+.46+.86*t()):r*2.5+.23*Xg(13.77*e);s=DE(d)+u;let f=Sh(e)+(a<2?0:(t()-.5)*.36),m=l?3.45:a?1.28+.22*t():1.36+.08*Xg(e*123+(r<0?-1:0)),g=qg[Math.floor(t()*qg.length)];l?i("solid",f,d,h,u,m,{part:"lorry",dir:n,body:g}):i("car",f,d,h,u,m,{dir:n,body:g,style:(e*13+a*3+r+1)%5})}}}for(let e of[-1,1]){let n=fr+e*(go*.5+La*2);for(let r of[-1,1]){let s=fr+r*(go*.5+La*4+1.98);i("solid",s,e*48,.28,37.5,.86,{part:"barrier"});for(let a=0;a<4;a++)i("tree",s+r*(3.9+t()*1.8),e*(13+a*13+t()*3),.19,.19,4.8+t()*2,{variant:a})}i("solid",fr,e*47,.28,38,.86,{part:"barrier"});for(let r of[12,38,64])i("lamp",fr,e*r,.22,.22,8.9);for(let r of[-1,1])i("solid",n+r*7.98,e*18,.165,.165,6.7,{part:"post"});i("solid",n,e*18,8.15,.43,2.88,{z:5.78,part:"gantry",dir:e})}}function Zg(i,t,e,n){let{x:r,y:s,rx:a,dir:l}=t;for(let u of e)for(let h of[-1,1]){let d=s+u*l;i.rod(r+h*(a-.13),d,n,n,.232,FE,[0,Fa/2,0]),i.rod(r+h*(a-.018),d,n,n*.64,.025,13949141,[0,Fa/2,0]),i.rod(r+h*(a-.007),d,n,n*.34,.012,ci,[0,Fa/2,0])}}function UE(i,t){let{x:e,y:n,rx:r,ry:s,h:a,body:l,style:u,dir:h}=t,{box:d}=i,f=2*r,m=2*s,g=a-.1,x=(b,y,_,E,w,S)=>d(e,n+b*h,y,_,E,w,S);Zg(i,t,[-s+.78,s-.78],.333),x(0,.38,f-.28,m-.13,.26,Ri),x(0,.606,f-.1,m-.05,.428,l),x(0,.82,f-.085,m-.07,.075,bh),x(0,(g+.82)/2,f-.24,m-.245,g-.82,u===4?l:Da),x(0,a-.05,f,m,.1,l),x(s-.123,(g+.82)/2,f-.255,.045,g-.825,Da),x(s-.02,.36,f-.2,.038,.113,Ri),x(-s+.02,.36,f-.2,.038,.113,Ri),x(s-.013,.57,.84,.024,.206,Ri),x(s-.018,.819,f-.08,.03,.04,5858154),x(-s+.022,.723,f-.22,.031,.073,Ri);for(let b of[-1,1])x(b*(s-.009),.487,.392,.015,.113,b>0?Or:_o);for(let b of[-1,1]){for(let y of[-1,1])d(e+b*(r-.36),n+y*h*(s-.016),.636,.388,.03,.143,y<0?$g:16774859),d(e+b*(r-.137),n+y*(s-.146),(g+.82)/2,.072,.106,g-.82,l);for(let y of[s-.91,-.22,-s+.81])d(e+b*(r-.12),n+y*h,(g+.82)/2,.054,.087,g-.82,Ri);d(e+b*(r-.095),n+h*(s-.76),.906,.16,.194,.114,l),d(e+b*(r-.22),n+h*(s-.8),.81,.33,.247,.038,bh),d(e+b*(r-.057),n-.23*h,.58,.018,.021,.34,ci);for(let y of[-.93,.04])d(e+b*(r-.047),n+y*h,.72,.028,.196,.043,ci);u===4&&(d(e+b*(r-.12),n+h*(s-.723),(g+.82)/2,.043,1.044,g-.841,Da),d(e+b*(r-.11),n-.72*h,.975,.058,1.72,.105,Or)),(u===3||u===4)&&Nn(i,e+b*(r-.13),n,.039,m-.7,Ri,a)}Nn(i,e,n+h*(s-.51),f-.29,.806,Da,a),Nn(i,e,n+h*(s-.248),f-.35,.065,5403522,a+.003),Nn(i,e,n-h*(s-.345),f-.33,.474,bh,a),(u===0||u===2)&&(Nn(i,e,n-.14*h,f-.46,m-2.35,bh,a),Nn(i,e,n-.13*h,f-.5,.091,l,a+.003))}function NE(i,t){let{x:e,y:n,rx:r,ry:s,h:a,body:l,dir:u}=t,{box:h}=i,d=2*r,f=n-1.18*u;Zg(i,t,[-s+.68,-s+1.63,s-1.01],.463),h(e,n,.74,d-.36,2*s-.16,.32,Ri),h(e,f,a*.5+.45,d-.12,2*s-2.36,a-.9,14803156),h(e,n+u*(s-1.13),1.584,d-.15,2.18,2.17,l),h(e,n+u*(s-.87),2.046,d-.108,1.705,.828,Da),h(e,n+u*(s-.027),1.07,d-.49,.049,.65,Ri),h(e,n+u*(s-1.11),2.71,d-.13,2.14,.12,l);for(let m of[-1,1]){let g=e+m*(r-.059);h(g,f,2.29,.078,5.98,.416,l),h(g,f,1.93,.078,5.98,.089,ci);for(let x=-3;x<=3;x++)h(g,f+x*.85,2.18,.057,.03,2.46,ci);h(e+m*.84,n+u*(s-.03),.97,.42,.054,.17,Or),h(e+m*.85,n-u*(s-.031),.89,.492,.057,.14,$g)}}function OE(i,t){let{box:e}=i,{x:n,y:r,ry:s}=t,a=2*s;e(n,r,.147,.56,a,.294,9867136),e(n,r,.5,.322,a,.717,Yg);for(let u=-s+.18;u<s;u+=4.25){e(n,r+u,.506,.34,.027,.7,ci);for(let h of[-1,1])e(n+h*.169,r+u,.674,.024,.23,.143,_o)}let l=r-Math.sign(r)*(s-.009);e(n,l,.52,.34,.017,.653,Ri);for(let u=0;u<3;u++)e(n,l-Math.sign(r)*.005,.254+u*.233,.323,.008,.102,_o)}function kE(i,t){let{x:e,y:n,h:r}=t,{rod:s,box:a}=i;s(e,n,r/2,.078,r,ci),s(e,n,.54,.201,1.08,Ri),s(e,n,.67,.205,.355,_o),a(e,n,r-.08,1.29,.338,.16,ci);for(let l of[-1,1])a(e+l*.436,n,r-.192,.403,.303,.066,Or)}function BE(i,t){let{x:e,y:n,dir:r}=t,{box:s,sign:a}=i,l=n-.419*r,u=[Fa/2,r===1?0:Fa,0];for(let h of[5.92,6.64])s(e,n,h,16.3,.32,.16,ci);for(let h=-10;h<=10;h++){let d=e+h*.738;s(d,n,6.28,.083,.13,.94,ci,[0,(-1)**h*.727,0])}for(let h of[-1,1]){let d=e+h*r*3.55,f=h<0;s(d,n-.22*r,7.29,6.72,.36,2.61,Or);let m=f?"#214048":"#126353",g=f?"#ffb437":"#f7f7e7";a(f?"QUEUE  AHEAD":r===1?"Millbrook":"Rock Valley",d,l,7.763,6.57,1.507,u,g,m),a(f?"ALL LANES   \u2022   STOP":r===1?"\u2193   NORTH   \u2193":"\u2193   SOUTH   \u2193",d,l,6.537,6.57,.948,u,g,m);for(let x=-2;x<=2;x++)s(d+x*1.36,n+.022*r,7.3,.071,.141,2.58,ci)}}function Jg(i,t){Nr(i,fr,0,0,36,200,6252653);for(let e=0;e<8;e++){let n=Sh(e);for(let r of[-1,1])Nn(i,n+r*.736,0,.39,198,5923688,-.001);if(e!==3&&e!==7)for(let r=-11;r<=11;r++)Nn(i,n+.5*La,8*r,.115,3.07,Or)}Nn(i,fr,0,go,198,8486771,-.001);for(let e of[-1,1]){let n=fr+e*(4*La+.5*go);Nn(i,n,0,.14,198,Or),Nn(i,fr+e*(.5*go-.09),0,.145,198,_o,.003);for(let r=-16;r<=16;r++)Nn(i,n+e*1.59,6*r,.086,5.91,Yg),Nn(i,n+e*1.04,6*r,.088,3.97,Or);for(let r=-8;r<=8;r++)Nn(i,fr+e*.689,r,1.39,.18,_o,.003,e*.536)}for(let e of t.obstacles)e.kind==="car"?UE(i,e):e.part==="lorry"?NE(i,e):e.part==="barrier"?OE(i,e):e.part==="gantry"?BE(i,e):e.part==="post"?i.rod(e.x,e.y,e.h*.5,.159,e.h,ci):e.kind==="lamp"?kE(i,e):e.kind==="tree"&&i.tree(e.x,e.y,0,e.h,e.variant)}var Jf={track:"Test track",empty:"Empty plane",village:"Millbrook",valley:"Rock Valley",ridge:"Alpine ridge",slalom:"Pylon slalom",steps:"Steps",pavers:"Pavers",crossing:"Blocked freeway"},{sin:Pn,cos:Qg,min:zE,max:t0,abs:Mh}=Math,e0=i=>(i=zE(1,t0(0,i)),i*i*(3-2*i)),Kg=(i,t)=>e0((t0(Mh(i),Mh(t))-3.5)/5);function VE(i){return i==="valley"?(t,e)=>Kg(t,e)*(.55*Pn(.153*t+.073*e)+.15*Pn(.39*t+.19*e)+.08*Qg(.87*e)+.08*Pn(.85*t-.91*e)+1.25*e0((Mh(e-1.8*Pn(.12*t))-4.8)/12)):i==="ridge"?(t,e)=>Kg(t,e)*(1.42*Pn(t*.15+.08*e)+.51*Pn(e*.19+t*.06)+.24*Pn(.32*t-.42*e)+.13*Pn(.71*t+.21*e)):i==="steps"?bg:i==="pavers"?Sg:()=>0}function HE(i,t){let e=[],n=(r,s,a,l,u,h,d={})=>{let f=t(s,a);e.push({x:s,y:a,rx:l,ry:u,z:f,h,kind:r,...d})};if(i==="crossing"&&jg(n),i==="village"){let r=[12866873,4618636,15384662,7243864,13882824];for(let s of[-1,1])for(let a=-4;a<=7;a++){let l=a*10+(a%2?1:-1);[20,60,-20].some(u=>Mh(l-u)<7)||(n("house",l,s*15.4,4.09,4.58,5.81,{wall:[15850432,11781308,10204091,14267548,15325613][(a+8+s)%5],roof:(a+s)%3===0?11426108:5465713}),n("tree",l+3,s*9.8,.19,.19,4.6,{season:(a+5+s)%3}))}for(let[s,a]of[-24,-10,4,12,26,42,52,71].entries())n("car",a,(s%2?1:-1)*5.16,2.17,.89,1.45,{paint:r[s%r.length]});for(let[s,a]of[-7,0,7,12,24,33,38,53].entries())n("person",a,(s%3===0?1:-1)*7.65,.45,.34,1.86,{shirt:r[(s+2)%5]});for(let[s,a]of[-12,12,28,50,69].entries())n("lamp",a,(s%2?-1:1)*6.85,.105,.105,5.55);n("drum",38,1.65,1,1,3)}if(i==="ridge"||i==="valley"){let r=i==="valley";for(let s=-6;s<=12;s++)for(let a of[-1,1]){let l=6.2*s+1.25*Pn(s*91+a*5),u=a*(9.8+1.8*Pn(34*s+a))+1.3*Pn(.11*l),h=(r?5:1.7)*(1+.54*Pn(s*16+a*4));(r||s%3!==1)&&n("crag",l,u,2.85+.55*Qg(s),2.12+.3*Pn(s),h),!r&&s%2===0&&n("pine",l+2.2,u+a*2.7,.29,.29,7+2*Pn(s+a))}for(let[s,a,l,u]of[[-12,2,2],[36,1.5,2.1],[48,-2.2,r?.85:1.35,r],[66,.5,2.8]])n(u?"stone":"crag",s,a,1.45,1.28,l);r&&(n("stone",55.5,-2.9,1.12,.87,.5),n("stone",62,-2.9,1.32,1.04,.63))}if(i==="slalom")for(let r=-4;r<=9;r++){let s=r*9.15+1,a=r>3?2.7*Pn(r*1.61):5.8*(r%2?1:-1);n("pylon",s,a,.62,.62,2.8,{id:r+5}),r>3&&n("pylon",s,a>0?6.7:-6.7,.62,.62,2.8,{id:r+5})}if(i==="steps"||i==="pavers"||i==="slalom")for(let r=-2;r<=5;r++)for(let s of[-1,1])n("rail",r*15,s*9.2,7.51,.13,.85);return e}function ER(i="track",t=!1){if(!Object.hasOwn(Jf,i))throw Error("Unknown course "+i);let e=VE(i),n=HE(i,e);t&&i==="village"&&(n.find(l=>l.kind==="car"&&l.x===26).x=31);let r=["empty","track","village","slalom","crossing"].includes(i),s={key:i,narrow:t,label:Jf[i],flat:r,height:e,obstacles:n};i==="steps"&&(s.stairs=Uf),i==="pavers"&&(s.paving=Mg);let a={...s,obstacles:Eg({...s,obstacles:n.map(l=>({...l}))})};return a.mount=l=>{let u=new Si;u.name=Jf[i],l.add(u);let h=Dg(u,i),{sun:d,horizon:f}=Fg(l,u,i,h),m=Lg(h,a);i==="track"?Ug(h,s):i==="village"?Ng(h,s):i==="crossing"?Jg(h,s):i==="ridge"||i==="valley"?Wg(h,s):i!=="empty"&&kg(h,s),h.flush();function g(E=0,w=0){let S=i==="steps"?e(E,w):0;i==="empty"&&m.position.set(E,w,0),f.position.set(E*.98,w*.98,S),d.target.position.set(E,w,S),d.position.set(E-7,w-10,S+16)}g();let x=l.fog,b=l.background,y={cloud:new $t(662309),map:new $t(1058096)},_="";return g.layer=E=>{if(_===E)return;_=E;let w=E==="world";for(let S of u.children)!S.isLight&&S!==d.target&&(S.visible=w);l.fog=w?x:null,l.background=w?b:y[E]},g.dispose=()=>{u.removeFromParent();let E=new Set,w=new Set;u.traverse(S=>{S.material&&E.add(S.material),S.geometry&&w.add(S.geometry),S.isInstancedMesh&&S.dispose()});for(let S of w)S.dispose();for(let S of E)S.map?.dispose(),S.dispose();d.shadow.dispose()},g},a}export{ie as a,Je as b,Qn as c,ec as d,ye as e,Fn as f,Dn as g,pn as h,Qa as i,ti as j,Eo as k,te as l,an as m,Ke as n,To as o,Ao as p,fi as q,Co as r,kd as s,di as t,ic as u,Zh as v,jd as w,Qd as x,jr as y,Ui as z,Ms as A,$E as B,Xd as C,$e as D,Qr as E,hc as F,Yx as G,cu as H,Us as I,Tp as J,Ap as K,HT as L,em as M,fn as N,Rn as O,s1 as P,si as Q,K as R,Le as S,un as T,$t as U,wi as V,en as W,ue as X,Be as Y,Ie as Z,Ar as _,En as $,Si as aa,Vu as ba,sa as ca,Kc as da,Gu as ea,Wu as fa,ls as ga,Xu as ha,da as ia,qu as ja,$u as ka,yn as la,ju as ma,ch as na,pg as oa,Jf as pa,ER as qa};
/*! Bundled license information:

three/build/three.core.js:
three/build/three.module.js:
  (**
   * @license
   * Copyright 2010-2025 Three.js Authors
   * SPDX-License-Identifier: MIT
   *)
*/

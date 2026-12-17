var{abs:Gi,sin:co,cos:lo,hypot:Uw,min:kr,max:Da,PI:cd,sqrt:sd,atan2:Ia,acos:py}=Math,Nw=cd*2,_t=.002,bi=3.1,qn=1.6,Mt=.052,Wi=.32,Xn=2.04,Si=1.71,ti=2.53,Fa=["L1","L2","L3","L4","R4","R3","R2","R1"],Mi=[2600,10500,6800,3200],ld=[30,240,120,60],ho=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],ut=(i,e,t)=>Da(e,kr(t,i)),hn=i=>[0,1,2,3,4,5,6,7].filter(e=>i>>e&1),un=Fa.map((i,e)=>(e+.5)*cd/4),uh=un.map(lo),fh=un.map(co);function Xi(i,e,t,n,r,s=0){let c=e*uh[i]+t*fh[i]-Wi,l=t*uh[i]-e*fh[i],u=sd(c*c+l*l),h=ut(.07+.52*(u-2.85),-.64,1.1),p=-sd(ti*ti-h*h),f=u-h,m=n-p,g=(f*f+m*m-Xn*Xn-Si*Si)/(2*Xn*Si),x=-py(ut(g,-.998,.998)),b=Ia(m,f)-Ia(Si*co(x),Xn+Si*lo(x));return r[s]=Ia(l,c),r[s+1]=b,r[s+2]=x,r[s+3]=Ia(p,h)-b-x,kr(1-g,.95-Gi(r[s]))}function mh(i,e=0){let t=1/0;for(let n=0;n<4;n++)t=kr(t,i[e+n]-ho[n][0],ho[n][1]-i[e+n]);return t}var dh=()=>0,ph='<geom type="plane" size="0 0 .1"/>',hh=new WeakMap;function od(i){if(!i||typeof i!="object")return{height:dh,ground:ph,obstacles:"",asset:""};if(hh.has(i))return hh.get(i);let e={key:i.key,ground:ph,asset:"",height:dh},t=(n,r)=>i.height(n,r);if(i.height&&!["track","flat","village","slalom"].includes(i.key)){let c=new Float32Array(519841),l=0,u=0;for(let h=0;h<721;h++)for(let p=0;p<721;p++){let f=t(p*.25-90,h*.25-90);if(!Number.isFinite(f))throw Error("Invalid terrain height");c[h*721+p]=f,l=kr(l,f),u=Da(u,f)}if(u-l>1e-5){let h=u-l;for(let p=0;p<c.length;p++)c[p]=(c[p]-l)/h;e.asset='<hfield name="terrain" size="'+[90,90,h,.4].join(" ")+'" nrow="721" ncol="721"/>',e.ground='<geom type="hfield" hfield="terrain" pos="0 0 '+l+'"/>',e.init=p=>p.hfield_data.set(c),e.height=t,e.span=90,e.spacing=.25}}return e.surfaceKinds=["ground",...(i.obstacles||[]).map(n=>n.kind||"solid")],e.obstacles=(i.obstacles||[]).map(({x:n,y:r,rx:s,ry:c,z:l,h:u})=>{let h=l??(i.height?t(n,r):0);if(![n,r,s,c,h,u].every(Number.isFinite)||kr(s,c,u)<=0)throw Error("Invalid obstacle");return'<geom type="box" size="'+[s,c,u/2].join(" ")+'" pos="'+[n,r,h+u/2].join(" ")+'"/>'}).join(""),hh.set(i,e),e}function ad(i,e,t){let n=Fa[i],r=(s,c,l)=>'<joint name="'+n+s+'" axis="'+c+'" range="'+l+'" armature="'+(e?0:t[s])+'" damping="'+(e?12:30)+'"/>';return'<body name="'+n+'" '+(e?"":'pos="'+[Wi*uh[i],Wi*fh[i],0].join(" ")+'" euler="0 0 '+un[i]+'"')+">"+(e?"<freejoint/>":r(0,"0 0 1","-.95 .95")+r(1,"0 -1 0","-.60 2.05"))+'<geom type="capsule" size=".035" fromto="0 0 0 2.04 0 0" mass="3.5"/><geom type="sphere" size=".066" pos="2.04 0 0" mass="3.25"/><body pos="2.04 0 0">'+r(2,"0 -1 0","-2.95 -.11")+'<geom type="capsule" size=".023" fromto="0 0 0 1.71 0 0" mass="3"/><geom type="sphere" size=".051" pos="1.71 0 0" mass="2.5"/><body pos="1.71 0 0">'+r(3,"0 -1 0","-2.80 .75")+'<geom type="capsule" size=".016" fromto="0 0 0 2.47 0 0" mass="2.5"/><geom name="pad'+i+'" type="sphere" size=".052" pos="2.53 0 0" mass=".875"/></body></body></body>'}function my(i,e=0,t=ld,n={}){let r=hn(i),s=hn(e);return typeof n=="string"&&(n={ground:n}),`<mujoco model="Opilio 10"><compiler angle="radian" autolimits="true"/>
 <option timestep=".002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="5" iterations="36"/>
 <default><geom condim="3" friction=".85 .004 .0001" solref=".032 1" solimp=".85 .96 .006"/></default>
 <asset>${n.asset||""}</asset>
 <worldbody>${n.ground||ph}
 <body name="hull" pos="0 0 3.1"><freejoint/><geom type="ellipsoid" size=".395 .335 .185" mass="123.75"/><geom type="sphere" size=".052" pos="0 0 -.275" mass="1.25"/>
 ${r.map(c=>ad(c,!1,t)).join("")}</body>
 ${s.map(c=>ad(c,!0,t)).join("")}${n.obstacles||""}</worldbody>
 <contact>${s.map(c=>'<exclude body1="hull" body2="'+Fa[c]+'"/>').join("")}</contact>
 <actuator>${r.map(c=>Mi.map((l,u)=>'<motor joint="'+Fa[c]+u+'" ctrlrange="-'+l+" "+l+'"/>').join("")).join("")}</actuator>
 </mujoco>`}var gy=new Set(["car","stone","slab","roof","step"]),_y=["upper link","upper hinge","middle link","lower hinge","lower link","pad"],vy=i=>({i,stillSince:null,settled:!1,links:[0,1,2].map(()=>({pos:[0,0,0],quat:[1,0,0,0]}))}),La=class i{constructor(e,t=255,n=un.map(s=>[3.17*lo(s),3.17*co(s)]),r={}){this.M=e,this.q=new Float64Array(39),this.v=new Float64Array(38),this.u=new Float64Array(32),this.fz=new Float64Array(8),this.fit=Array.from({length:8},()=>[0,0,0]),this.t=0,this.loose=0,this.clip=this.contacts=0,this.fault="",this.arm=r.arm||ld,this.scale=r.scale||1,this.world=r.world&&Array.isArray(r.world.obstacles)?od(r.world):r.world??od(r.course),this.height=this.world.height||dh,this.hipHeight=ut(r.hipHeight??bi,qn,bi);let s=r.x??0,c=r.y??0,l=r.z??this.hipHeight+this.height(s,c),u=r.yaw??0,h=lo(u),p=co(u);this.q.set([s,c,l,lo(u/2),0,0,co(u/2)]);for(let f=0;f<8;f++){let[m,g]=n[f],x=this.height(s+h*m-p*g,c+p*m+h*g);Xi(f,m,g,Mt+x-l,this.q,7+f*4)}this.workPositive=this.workNegative=this.absPower=this.violationTime=this.torque2Integral=this.jointViolation=0,this.jointMargin=1/0,this.buf=new e.DoubleBuffer(6);try{this.build(t)}catch(f){throw i.prototype.destroy.call(this),f}}build(e){let{M:t,m:n,d:r,q:s,v:c}=this,l={},u=this.debris||[];if(n){t.mj_forward(n,r);for(let f of this.debris)l[f.i]=[r.qpos.slice(f.b,f.b+9),r.qvel.slice(f.c,f.c+8)];for(let f=0;f<this.active.length;f++){let m=this.active[f];if(e>>m&1)continue;let g=2+3*f;t.mj_objectVelocity(n,r,t.mjtObj.mjOBJ_XBODY.value,g,this.buf,0);let[x,b,y,v,T,w]=this.buf.GetView(),M=r.xmat,R=g*9;l[m]=[[...r.xpos.slice(3*g,3*g+3),...r.xquat.slice(4*g,4*g+4),s[9+m*4],s[10+m*4]],[v,T,w,...[0,1,2].map(C=>x*M[R+C]+b*M[R+C+3]+y*M[R+C+6]),c[8+m*4],c[9+m*4]]],this.loose|=1<<m}}this.src=my(e,this.loose,this.arm,this.world);let h=this.m=t.MjModel.from_xml_string(this.src);this.world.init?.(h);let p=this.d=new t.MjData(h);this.mask=e,this.active=hn(e),this.mass=125+15.625*this.active.length,p.qpos.set(s.subarray(0,7)),p.qvel.set(c.subarray(0,6)),p.time=this.t,this.hullGeom=h.geom_bodyid.indexOf(1),this.pad=new Int16Array(h.ngeom).fill(-1),this.bgeom=this.hullGeom+2+6*this.active.length,this.endGeom=this.bgeom+6*hn(this.loose).length,this.active.forEach((f,m)=>{p.qpos.set(s.subarray(7+4*f,11+4*f),7+4*m),p.qvel.set(c.subarray(6+4*f,10+4*f),6+4*m),this.pad[this.hullGeom+7+6*m]=f}),this.debris=hn(this.loose).map((f,m)=>{let g=u.find(b=>b.i===f)||vy(f),x=this.active.length;return g.root=2+3*(x+m),g.b=7+4*x+9*m,g.c=6+4*x+8*m,p.qpos.set(l[f][0],g.b),p.qvel.set(l[f][1],g.c),g}),n&&(r.delete(),n.delete()),t.mj_forward(h,p),this.read()}detach(e){this.detachMask(this.mask&~(1<<e))}detachMask(e){(e&this.mask)!==this.mask&&(this.build(e&this.mask),this.u.fill(0))}updateDebris(){let e=this.d.qvel;for(let t of this.debris){if(t.settled)continue;let n=t.c,r=t.grounded&&!t.touching;for(let s=0;s<8;s++)if(Gi(e[n+s])>(s<3?.06:.16)){r=!1;break}r?(t.stillSince??=this.t,this.t-t.stillSince>=.35&&(t.settled=!0)):t.stillSince=null}}collision(e,t,n,r,s=!1){let c=e-this.hullGeom-2,l={leg:c<0?-1:this.active[Math.floor(c/6)],part:c<0?"hull":_y[c%6],id:t,kind:n,reason:r,time:this.t};n==="debris"&&(this.debrisStrike??=l),n==="walker"&&(this.selfStrike??=l),!s&&(this.strike??=l,this.fault=this.strike.reason)}contact(e,t){let n=e.geom1,r=e.geom2,s=n>=this.hullGeom&&n<this.bgeom,c=s?n:r,l=s?r:n;if(c<this.hullGeom||c>=this.bgeom){if(!this.debris.length)return;let x=n>=this.bgeom?this.debris[Math.floor((n-this.bgeom)/6)]:null,b=r>=this.bgeom?this.debris[Math.floor((r-this.bgeom)/6)]:null;x&&(r<this.hullGeom||b?.settled)&&e.frame[2]<-.25&&(x.grounded=!0),b&&(n<this.hullGeom||x?.settled)&&e.frame[2]>.25&&(b.grounded=!0);return}if(l>=this.bgeom){let x=this.debris[Math.floor((l-this.bgeom)/6)];return x.touching=!0,this.collision(c,l,"debris","Debris strike",!x.settled)}if(l>=this.hullGeom)return this.collision(c,l,"walker","Leg collision");let u=l===0?"ground":this.world.surfaceKinds?.[l]||"solid",h=this.pad[c];if(h<0)return this.collision(c,l,u,"Body strike");let p=s?-e.frame[2]:e.frame[2];if(l===0){if(p<.75&&Gi(e.dist)<1e-12)return;this.groundMask|=1<<h,p>=.75&&(this.soleMask|=1<<h)}else{if(this.obstacleMask|=1<<h,!gy.has(u))return this.collision(c,l,u,"Unsafe footing");let[x,b,y]=this.fit[h],v=l*3,T=this.d.geom_xpos,w=this.m.geom_size,M=T[v+2]+w[v+2];if(p<.999||Gi(y-Mt-M)>.023)return this.collision(c,l,u,"Pad side strike");if(kr(w[v]-Gi(T[v]-x),w[v+1]-Gi(T[v+1]-b))<Mt+.04)return this.collision(c,l,u,"Pad at edge");if(this.t===0&&!this.survey&&Gi(e.dist)<1e-9)return;let R=this.survey?.patchAt(x,b,Mt+.025);if(!R||R.id!==l||Gi(R.z-M)>.001||!this.crossing?.allowed?.has(R))return this.collision(c,l,u,"Unverified footing")}this.contacts|=1<<h,this.M.mj_contactForce(this.m,this.d,t,this.buf);let f=this.buf.GetView(),m=e.frame,g=f[0]*m[2]+f[1]*m[5]+f[2]*m[8];this.fz[h]+=s?-g:g}read(){let{q:e,v:t,d:n,active:r}=this,s=n.qpos,c=n.qvel,l=n.geom_xpos;for(let h=0;h<7;h++)e[h]=s[h];for(let h=0;h<6;h++)t[h]=c[h];let u=1/0;for(let h=0;h<r.length;h++){let p=r[h],f=3*(this.hullGeom+7+6*h),m=this.fit[p];m[0]=l[f],m[1]=l[f+1],m[2]=l[f+2];for(let g=0;g<4;g++)e[7+4*p+g]=s[7+4*h+g],t[6+4*p+g]=c[6+4*h+g];u=kr(u,mh(e,7+4*p))}this.jointMargin=u,this.jointViolation=Da(this.jointViolation,-u),this.contacts=this.obstacleMask=this.groundMask=this.soleMask=0,this.fz.fill(0),this.strike=this.debrisStrike=this.selfStrike=null;for(let h of this.debris)h.grounded=h.touching=!1;if(n.ncon){let h=n.contact;try{for(let f=0;f<n.ncon;f++){let m=h.get(f);try{this.contact(m,f)}finally{m.delete()}}}finally{h.delete()}let p=this.groundMask&~this.soleMask;for(let f=0;f<r.length;f++){let m=r[f];p>>m&1?(this.collision(this.hullGeom+7+6*f,0,"ground","Pad side strike"),this.contacts&=~(1<<m),this.fz[m]=0):this.fz[m]=Da(0,this.fz[m])}}if(this.debris.length){this.updateDebris();let h=n.xpos,p=n.xquat;for(let f of this.debris)for(let m=0;m<3;m++){let g=f.root+m,x=f.links[m];for(let b=0;b<3;b++)x.pos[b]=h[3*g+b];for(let b=0;b<4;b++)x.quat[b]=p[4*g+b]}}}physics(){let{M:e,m:t,d:n,q:r,active:s}=this;e.mj_step(t,n),e.mj_rnePostConstraint(t,n);let c=n.qpos,l=n.actuator_force,u=0,h=0,p=0;for(let m=0;m<s.length;m++)for(let g=0;g<4;g++){let x=s[m],b=l[4*m+g],y=b*(c[7+4*m+g]-r[7+4*x+g]);y>0?u+=y:h-=y,p+=b*b}if(this.absPower=(u+h)/_t,this.workPositive+=u,this.workNegative+=h,this.torque2Integral+=p*_t,this.t+=_t,this.read(),this.jointMargin<0&&(this.violationTime+=_t),this.crossing){let m=0,g=0;for(let x of s)this.fz[x]>40&&(g+=this.fit[x][2]-Mt,m++);m>=2&&(this.supportDatum=g/m)}else this.supportDatum=void 0;let f=r[2]-(this.supportDatum??this.height(r[0],r[1]));Gi(n.time-this.t)>1e-6||!Number.isFinite(f)?this.fault="Solver reset":this.strike?this.fault=this.strike.reason:f<Math.max(.64,this.hipHeight-1.25)||f>this.hipHeight+1.25?this.fault="Height limit":r[4]**2+r[5]**2>.0669872981&&(this.fault="Tilt limit")}destroy(){this.d?.delete(),this.m?.delete(),this.buf?.delete(),this.d=this.m=this.buf=null}};var hd={pairs:.95,ripple:.9,wave:.45,crawl:.4},ls=i=>Object.hasOwn(hd,i),ur=i=>i==="climb"||i==="precise",uo=i=>ls(i)?hd[i]:i==="climb"?.7:i==="precise"?.35:i==="strider"?1.5:1/0,Ua=(i,e=1/i.length)=>{let t=Array(8).fill(0);return i.forEach((n,r)=>t[n]=e*r),t},Bw={climb:"Step over",precise:"Careful climb",pairs:"Classic pairs",ripple:"Classic ripple",wave:"Classic wave",crawl:"Classic crawl",stride:"Long stride",run:"Run",gallop:"Gallop",trot:"Diagonal trot",strider:"Tripod stride",bound:"Short bound"},ud=(i,e,t)=>i==="bound"&&e>=6&&t.assist&&!t.reference;function gh(i,e,t,n,r={}){let s=ut(4.22/Math.max(.2,t),.78,1);if(ud(i,e,r))return[.85,.46,.14,.025,2,.23];if(i==="run"&&e===4&&r.assist&&!r.reference&&n&&(n&15)===n>>4)return[1,.47,.15,.025/.65,2,.135];if(r.assist&&r.hipHeight===qn&&i==="run"&&e>=6)return[.9108*s,.405,e===7?.32:.14,e===7?.06:.03,2,.135];if(r.assist&&r.hipHeight===qn&&i==="gallop"&&(n===189||e===8))return[.846*s,.4,.14,.03,1,.355];if(e<=5&&(i==="pairs"||i==="ripple"))return[1.72,.807,.105,0,1,.3];switch(i){case"climb":if(e===8)return[2.6,.54,.18,0,1,.3];case"precise":return[5,.77,.18,0,1,.3];case"pairs":return[1.86,.753,.115,0,1,.3];case"ripple":return[1.86,.764,.105,0,1,.3];case"wave":return[3.52,.876,.082,0,1,.3];case"crawl":return[3.68,.89,.07,0,1,.3];case"strider":return[1.5,.69,.11,0,3,.17];case"swing":return[1.26,.69,.19,.05,3,.19];case"stride":return[1.24,.47,.115,.02/(e<=4?.65:1),2,.14];case"trot":return[1.02,.485,.11,.02/(e<=4?.65:1),2,.135];case"gallop":return[.846*s,.4,.32,.145,1,.355];case"bound":return[.5432,.46,.12,.114,2,.135];default:return[.9108*s,.405,.32,.114,2,.135]}}function yy(i,e){return(i?[0,.5,0,.5,0,.5,0,.5]:[0,.5,.25,.75,0,.5,.25,.75]).map(n=>(1+n+.012-e)%1)}function fd(i,e,t,n,r={}){let s=hn(i),c=s.length,l=e.travel,[u,h,p,f,m,g]=gh(t,c,n,i,r);c<=4?f*=.65:c===5&&(f*=.85),u=r.T??u,p=r.lift??p,f=r.amp??f,h=r.duty??h;let x=[],b=(y,v,T=0,w=1,M=0)=>x.push({name:y,phase:v,duty:ut(h+T,.29,.94),T:u*w,lift:p,amp:f,freq:m,mid:g,penalty:M});if(c<3)return[{name:"Hold",phase:Array(8).fill(0),duty:1,T:.64,lift:0,amp:0,freq:1,mid:0,penalty:0}];if(ur(t)){let y=t==="climb"&&c===8;b(y?"High step \xB7 fours":"High step \xB7 pairs",yy(y,h))}else if(t==="pairs"&&c>5)b("Opposite pairs",[0,.5,.25,.75,0,.5,.25,.75]);else if(t==="wave")b("Single wave",Ua(s));else if(t==="ripple"||t==="crawl"||t==="pairs"){let y=Math.ceil(c/2),v=[];for(let T=0;T<y;T++)v.push(s[T]),T+y<c&&v.push(s[T+y]);b(t==="crawl"?"Crawl and settle":t==="pairs"?"Split pairs":"Staggered ripple",Ua(v))}else if(t==="strider"&&c===3){let y=s.findIndex(T=>i>>(T+3)%8&1&&i>>(T+5)%8&1),v=(Math.max(0,y)+2)%3;b("Rolling tripod",Ua(s.slice(v).concat(s.slice(0,v))))}else if(ud(t,c,r)){let y=s.filter(T=>l[T][0]>Math.abs(l[T][1])),v=c===6&&y.length===2?y:s.filter(T=>l[T][0]>=0);b("Fore\u2013aft bound",l.map((T,w)=>v.includes(w)?.5:0))}else if(t==="bound")b("Synchronous",Array(8).fill(0));else if(t==="gallop"){let y=s.slice().sort((w,M)=>l[w][0]-l[M][0]),v=r.assist&&r.hipHeight===qn&&i===189,T=y.slice(v?-2:Math.floor(c/2));for(let w of[!1,!0])for(let M of[!0,!1]){let R=Array(8).fill(0);for(let O of s){let F=T.includes(O),P=l[O][1]>0===(F||!w?M:!M);R[O]=F?P?.445:.315:P?.14:0}let C=Math.min(...s.map(O=>R[O]));for(let O of s)R[O]-=C;b((w?"Rotary":"Transverse")+(M?" L":" R"),R,0,1,w?.025:0)}}else if(t==="swing"||c===3){for(let[y,v]of[s,[s[0],...s.slice(1).reverse()]].entries())b(y?"Reverse arc":"Forward arc",Ua(v),0,1,.02*y);t!=="swing"&&b("Synchronous",Array(8).fill(0),0,1,.05)}else{let y=[];for(let T=1;T<i;T++){if((i&T)!==T||!(T>>s[0]&1)||Math.abs(c-2*hn(T).length)>1)continue;let w=0;for(let M of[T,i^T]){let R=0,C=0,O=hn(M);for(let F of O)R+=l[F][0],C+=l[F][1];w+=(R*R+C*C)/O.length**2}y.push({m:T,cost:w})}let v=y.sort((T,w)=>T.cost-w.cost);for(let T=0;T<Math.min(2,v.length);T++){let w=Array.from({length:8},(M,R)=>v[T].m>>R&1?0:.5);T===1&&v[T].cost>v[0].cost+1.4||(b(c===4?"Diagonal A\u2013B":t==="stride"?"Long exchange":"Alternating",w,0,1,T*.025),c===4&&b("Diagonal B\u2013A",w.map(M=>.5-M),0,1,.005),t!=="trot"&&b("Extended stance",w,.055,.96,.025))}}return x}var{cos:qi,sin:$i,min:rn,max:sn,abs:fr,hypot:vh,atan2:xy,ceil:dd,PI:Sy}=Math,by=i=>xy($i(i),qi(i)),ni=(i,e,t)=>i+(e-i)*t,My=i=>i*i*i*(10+i*(-15+6*i)),_h=["upper link","middle link","shin","pad"],pd=[.069,.055,.025,Mt],wy=(i,e)=>vh(e[0]-i[0],e[1]-i[1]);function Na(i,e,t,n,r=n){let s=0,c=1;for(let l=0;l<3;l++){let u=l===2?r:n,h=t.lo[l]-u,p=t.hi[l]+u,f=i[l],m=e[l]-f;if(fr(m)<1e-9){if(f<h||f>p)return!1;continue}let g=(h-f)/m,x=(p-f)/m;if(s=sn(s,rn(g,x)),c=rn(c,sn(g,x)),s>c)return!1}return!0}function yh(i,e,t,n,r){let s=un[i]+t,c=s+n[0],l=qi(c),u=$i(c),h=[e[0]+Wi*qi(s),e[1]+Wi*$i(s),e[2]],p=(g,x,b)=>[g[0]+x*qi(b)*l,g[1]+x*qi(b)*u,g[2]+x*$i(b)],f=p(h,Xn,n[1]),m=p(f,Si,n[1]+n[2]);return[h,f,m,p(m,ti-.06,n[1]+n[2]+n[3]),r]}var md=(i,e)=>({id:i.id,kind:i.kind,lo:[i.x0,i.y0,i.z0-.18],hi:[i.x1,i.y1,e?.z??i.z1+.14],top:e}),gd=class{constructor(e){this.map=e,this.boxes=[],this.issue=null,this.avoided=0}scan(e){let t=this.map;this.boxes=[],this.issue=null;let n=new Map(t.patches.map(r=>[r.id,r]));for(let r of t.volumes.values()){if(r.x1<e.q[0]-27||r.x0>e.q[0]+27||r.y1<e.q[1]-27||r.y0>e.q[1]+27)continue;let s=md(r,n.get(r.id));s.top&&(s.lo[2]=rn(s.lo[2],t.height(r.x0,r.y0)-.1)),this.boxes.push(s)}this.loose=[],this.fallen=[];for(let r of t.scatter.values()){let s=md(r);s.hi[2]=r.z1+.035,this.fallen.push(s),r.settled&&(this.loose.push(s),s.hi[2]>t.height(r.x0,r.y0)+.48&&this.boxes.push(s))}this.crossing=e.crossing}region(e,t=5.5){let n=e[0],r=e[1];return this.boxes.filter(s=>s.lo[0]<n+t&&s.hi[0]>n-t&&s.lo[1]<r+t&&s.hi[1]>r-t)}hit(e,t,n,r=null){let s=t[4];for(let c of n){let[l,u,h]=c.lo,[p,f,m]=c.hi,g=c.id<0,x=g?.037:c.top?.055:.135,b=c.top&&this.crossing?.allowed.has(c.top);for(let y=0;y<4;y++){let v=t[y===3?4:y],T=t[y+1],w=pd[y]+x;if(rn(v[0],T[0])>p+w||sn(v[0],T[0])<l-w||rn(v[1],T[1])>f+w||sn(v[1],T[1])<u-w||rn(v[2],T[2])>m+w||sn(v[2],T[2])<h-w)continue;let M=b&&y>=2?y===3?Mt+.018:.043:w;if(Na(v,T,c,w,M)&&!(y===3&&b&&s[2]>=m+Mt-.012&&this.map.patchAt(s[0],s[1],.095)===c.top))return{leg:e,part:_h[y],box:c}}if(r)for(let y=0;y<3;y++){let v=r[y],T=r[y+1],w=t[y],M=t[y+1],R=pd[y]+.04;if(rn(v[0],T[0],w[0],M[0])>p+R||sn(v[0],T[0],w[0],M[0])<l-R||rn(v[1],T[1],w[1],M[1])>f+R||sn(v[1],T[1],w[1],M[1])<u-R||rn(v[2],T[2],w[2],M[2])>m+R||sn(v[2],T[2],w[2],M[2])<h-R)continue;let C=sn(fr(v[0]-w[0]),fr(v[1]-w[1]),fr(v[2]-w[2]),fr(T[0]-M[0]),fr(T[1]-M[1]),fr(T[2]-M[2])),O=dd(C/.08);for(let F=1;F<O;F++){let P=F/O,A=[ni(v[0],w[0],P),ni(v[1],w[1],P),ni(v[2],w[2],P)],B=[ni(T[0],M[0],P),ni(T[1],M[1],P),ni(T[2],M[2],P)];if(Na(A,B,c,R))return{leg:e,part:_h[y],box:c}}}if(r)for(let y=0;y<5;y++){let v=r[y],T=t[y],w=[.07,.07,.054,.026,Mt][y];if(!(rn(v[2],T[2])>m+w+.026||!Na(v,T,c,w+.03,w+.012))&&!(y===4&&b&&rn(v[2],T[2])>=m+Mt-.012&&this.map.patchAt(v[0],v[1],.095)===c.top&&this.map.patchAt(T[0],T[1],.095)===c.top))return{leg:e,part:_h[rn(y,3)],box:c}}}return null}flight(e,t,n){let r=this.region(e.q),s=this.loose||[];if(this.fallen.length){let h=e.q[0]-e.X,p=e.q[1]-e.Y,f=n.from[0]+h,m=n.from[1]+p,g=n.end[0]-n.from[0],x=n.end[1]-n.from[1];for(let b of this.fallen){let y=.5*(b.lo[0]+b.hi[0])-f,v=.5*(b.lo[1]+b.hi[1])-m,T=ut((g*y+x*v)/sn(1e-4,g*g+x*x),0,1);if((y-T*g)**2+(v-T*x)**2<.34**2&&b.hi[2]<sn(n.from[2],n.end[2])+.5){n.lift=sn(n.lift,.23);break}}}if(!s.length)return this.testFlight(e,t,n,r);let c=r.concat(s),l=this.testFlight(e,t,n,c);if(!l||l.box.id>0)return l;let u=n.lift;for(let h of[u+.12,u+.24])if(n.lift=h,l=this.testFlight(e,t,n,c),!l)return null;return n.lift=u,l}testFlight(e,t,n,r){if(!r.length)return null;let s=null,c=e.q[0]-e.X,l=e.q[1]-e.Y;for(let u=0;u<=20;u++){let h=u/20,p=n.dur*h,f=_d(n,h);f[0]+=c,f[1]+=l;let m=[e.q[0]+p*e.vx,e.q[1]+p*e.vy,e.zbase],g=vd(t,f,m,e.ang+p*e.rotSpeed),x=this.hit(t,g,r,s);if(x)return x;s=g}return null}predict(e,t,n,r){if(!this.boxes.length||t.length<2||!e.p||!e.active.length)return null;let s=e.p,c=s.T*(1-s.duty),l=rn(e.cap,r),[u,h]=e.q;if(l<.01&&vh(e.vx,e.vy)<.1&&fr(e.rotSpeed)<.01)return null;let p=sn(.18,l,vh(e.vx,e.vy)),f=rn(15,sn(4.6,p*p/2.9+2.9)),m=rn(5.5,sn(1.4,f/p)),g=this.region(e.q,f+5.7);if(!g.length)return null;let x=M=>e.ang+ut(by((e.aimYaw??e.heading)-e.ang),-.39*M,.39*M),b=M=>{let R=l*M,C=rn(.26,M)*sn(0,1-M*.55);for(let O=1;O<t.length;O++){let F=t[O-1],P=t[O],A=wy(F,P);if(R<=A&&A>1e-6)return[ni(F[0],P[0],R/A)+C*(e.vx-l*qi(n)),ni(F[1],P[1],R/A)+C*(e.vy-l*$i(n))];R-=A}return t.at(-1).slice()},y=[],v=[],T=[u-e.X,h-e.Y];for(let M of e.active){let R=e.air[M],C=(s.phase[M]+s.duty-e.phase+1)%1*s.T;C>s.T-.0021&&!R&&(C=0);let O=F=>[F[0]+T[0],F[1]+T[1],F[2]];R&&(R={...R,start:R.start-e.t,from:O(R.from),end:O(R.end)},C<R.start+R.dur&&(C+=s.T)),y[M]={foot:e.fit[M].slice(),lift:C,a:R}}let w=dd(m/rn(.085,sn(.023,c/8)));for(let M=0;M<=w;M++){let R=m*M/w,C=b(R),O=x(R);C[2]=M===0?e.q[2]:(e.hipHeight??bi)+this.map.height(C[0],C[1]);let F=g.filter(P=>P.lo[0]<C[0]+5.5&&P.hi[0]>C[0]-5.5&&P.lo[1]<C[1]+5.5&&P.hi[1]>C[1]-5.5);for(let P of F)if(Na(C,C,P,.5,.43))return{leg:-1,part:"hull",box:P,body:C,t:R};for(let P of e.active){let A=y[P];if(A.a&&R>=A.a.start+A.a.dur&&(A.foot=A.a.end,A.a=null),!A.a&&R>=A.lift){let W=A.lift+c+.5*s.T*s.duty,Y=x(W),q=e.pose.body[P],$=b(W),G=$[0]+q[0]*qi(Y)-q[1]*$i(Y),j=$[1]+q[1]*qi(Y)+q[0]*$i(Y);A.a={from:A.foot,end:[G,j,this.map.height(G,j)+Mt],start:A.lift,dur:c,lift:s.lift},A.lift+=s.T}if(!F.length){v[P]=null;continue}let B=A.a?_d(A.a,ut((R-A.a.start)/A.a.dur,0,1)):A.foot,U=vd(P,B,C,O),H=this.hit(P,U,F,v[P]);if(H)return{...H,body:C,t:R};v[P]=U}}return null}};function _d(i,e){let t=My(e);return[ni(i.from[0],i.end[0],t),ni(i.from[1],i.end[1],t),ni(i.from[2],i.end[2],t)+i.lift*$i(Sy*e)**2]}function vd(i,e,t,n){let r=e[0]-t[0],s=e[1]-t[1],c=qi(n),l=$i(n),u=[];return Xi(i,r*c+s*l,s*c-r*l,e[2]-t[2],u),yh(i,t,n,u,e)}var{sin:$n,cos:Fn,min:Yi,max:wi,abs:fo,ceil:Xw,hypot:Sd,floor:us,atan2:ka}=Math,hs=(i,e)=>Sd(e[0]-i[0],e[1]-i[1]),xh=i=>(i=ut(i,0,1),i*i*i*(10+i*(-15+6*i))),Ey=i=>ka($n(i),Fn(i)),Oa=1.53,bd=[[0,0]];for(let i of[.15,.29,.44,.62,.82,1.02])for(let e=0;e<12;e++)bd.push([i*Fn(e*Math.PI/6),i*$n(e*Math.PI/6)]);function po(i,e,t){let{from:n,end:r,peak:s}=i,c=s-n[2],l=s-r[2],u=c>.36,h=l>.36,p=xh((e-(u?.26:.04))/(1-(u?.26:.04)-(h?.26:.04)));return t[0]=n[0]+p*(r[0]-n[0]),t[1]=n[1]+p*(r[1]-n[1]),t[2]=s-c*(1-xh(e/(u?.49:.51)))-l*xh((e-(h?.51:.49))/(h?.49:.51)),t}var yd=(i,e,t)=>us((e-i.origin)/i.cell)+i.size*us((t-i.origin)/i.cell);function Ty(i,e){return Sd(wi(0,i.x0-e.x1,e.x0-i.x1),wi(0,i.y0-e.y1,e.y0-i.y1))<.7}var xd=class{constructor(e){this.map=e,this.passable=new Uint8Array(e.size**2),this.preview=[],this.next=[],this.reason="",this.status="Surveying"}surfaces(e,t){this.clearance=e.clearance;let n=this.map,r=n.size,s=n.cell,{origin:c}=n,l=n.patches.filter(f=>Yi(f.x1-f.x0,f.y1-f.y0)>.44),u=new Set;for(let f of l){let m=n.height((f.x0+f.x1)*.5,(f.y0+f.y1)*.5);(e.tick===0&&e.active.filter(x=>{let b=e.fit[x];return fo(b[2]-Mt-f.z)<.01&&n.patchAt(b[0],b[1],.12)===f}).length>=3||fo(f.z-m)<=Oa||e.active.some(x=>e.fz[x]>40&&n.patchAt(...e.fit[x].slice(0,2),.04)===f))&&u.add(f)}let h=!0;for(;h;){h=!1;for(let f of l)if(!u.has(f)){for(let m of u)if(fo(f.z-m.z)<=Oa&&Ty(f,m)){u.add(f),h=!0;break}}}this.allowed=u,this.nearby=l.filter(f=>f.x1>e.q[0]-25&&f.x0<e.q[0]+25&&f.y1>e.q[1]-25&&f.y0<e.q[1]+25);let p=t.passable=this.passable;p.fill(0);for(let f of u){let m=wi(0,us((f.x0-c-.51)/s)),g=Yi(r-1,us((f.x1-c+.51)/s));for(let x=wi(0,us((f.y0-c-.51)/s)),b=Yi(r-1,us((f.y1-c+.51)/s));x<=b;x++)for(let y=m+x*r;y<=g+x*r;y++)n.rigid[y]&&n.top[y]<=f.z+.02&&!n.transient[y]&&(p[y]=1)}}check(e,t,n,r,s=null){let c=t[0]-n[0],l=t[1]-n[1],u=Fn(r),h=$n(r),p=[];if(Xi(e,u*c+h*l,u*l-h*c,t[2]-n[2],p)<.045||mh(p)<.07)return!1;if(this.clearance){let y=yh(e,n,r,p,t.slice()),v=this.clearance.hit(e,y,this.local,s?.prev);if(s&&(s.prev=y),v)return this.lastHit=v,!1}let f=un[e]+r+p[0],m=p[1]+p[2]+p[3],g=-$n(m)*ti,x=-Fn(m)*ti*Fn(f),b=-Fn(m)*ti*$n(f);for(let y of this.nearby){if(y.z<t[2]-.024)continue;let v=ut((y.z+.04-t[2])/g,0,1);for(let T=0;T<=4;T++){let w=t[0]+x*v*T*.25,M=t[1]+b*v*T*.25;if(w>=y.x0-.055&&w<=y.x1+.055&&M>=y.y0-.055&&M<=y.y1+.055)return!1}}return!0}choose(e,t,n,r,s,c,l,u){let h=this.map,p=[],f=[],m=null,g=1/0;for(let[x,b]of bd){let y=x*x+b*b;if(y>g+.02)break;let v=n[0]+x,T=n[1]+b,w=yd(h,v,T),M=h.patchAt(v,T,.155),R;if(M&&this.allowed.has(M))R=M.z;else if(h.terrain[w]&&!h.blocked(v,T,.165))R=h.height(v,T);else continue;let C=[v,T,R+Mt];if(fo(C[2]-t[2])>Oa||hs(t,C)>2.98||!this.check(e,C,c,l+u)||!this.check(e,C,s,l+u))continue;let O=wi(t[2],C[2])+.165;for(let U=1;U<14;U++){let H=U/14,W=t[0]+H*(v-t[0]),Y=t[1]+H*(T-t[1]),q=yd(h,W,Y);if(h.occupied[q]&&!this.passable[q]){O=1/0;break}h.terrain[q]&&(O=wi(O,h.z[q]+Mt+.115)),h.occupied[q]&&(O=wi(O,h.top[q]+Mt+.135))}if(O-Yi(C[2],t[2])>Oa+.2)continue;let F={from:t,end:C,peak:O},P=!0,A={};for(let U=0;U<=16;U++){let H=U/16;po(F,H,f);for(let W=0;W<3;W++)p[W]=r[W]+(s[W]-r[W])*H;if(!this.check(e,f,p,l+H*u,A)){P=!1;break}}if(!P)continue;let B=y+.008*fo(R+Mt-t[2])+.04*wi(0,hs(t,C)-1.95)**2;B<g&&(m={i:e,from:t,to:C,peak:O,raised:!!M,kind:M?.kind,id:M?.id},g=B)}return m}forecast(e,t,n){let{p:r,active:s,phase:c}=e,l=r.T,u=l*(1-r.duty);this.preview=[],this.next=[],this.reason="",this.distance=0;let h=e.mode==="climb"&&e.mask===255,p=Yi(n,h?.7:.35);if(this.status="Flat approach",this.speed=p,s.length<6){this.status=this.reason="Need 6 legs",this.speed=0;return}if(t.length<2||p<.01){this.speed=0,this.status="Holding";return}let f=[],m=e.q[0]-e.X,g=e.q[1]-e.Y,x=e.dest.map((w,M)=>{let R=e.air[M]?.end||w;return[R[0]+m,R[1]+g,R[2]]}),b=w=>e.ang+ut(Ey(e.heading-e.ang),-.22*w,.22*w),y=w=>{let M=p*w;for(let R=1;R<t.length;R++){let C=t[R-1],O=t[R],F=hs(C,O);if(F>=M&&F>1e-6)return[C[0]+M*(O[0]-C[0])/F,C[1]+M*(O[1]-C[1])/F];M-=F}return[...t.at(-1)]};for(let w of s){let M=(r.phase[w]+r.duty-c+1)%1*l;M>l-.0021&&!e.air[w]&&(M=0),e.air[w]&&M<e.air[w].start+e.air[w].dur-e.t&&(M+=l);for(let R=0;R<9&&R*l*p<13;R++)f.push([M+R*l,w])}f.sort((w,M)=>w[0]-M[0]);let v=()=>s.reduce((w,M)=>w+x[M][2]-Mt,0)/s.length;for(let w=0;w<f.length;){let M=f[w][0],R=[],C=M+u,O=C+.5*l*r.duty,F=y(M),P=y(C),A=y(M+l),B=y(O),U=b(O),H=(e.hipHeight??bi)+v();this.local=this.clearance?.region(P,7),F.push(H),P.push(H),A.push(H);let W=!0;for(let[q,$]of[F,y(M+u/2),P])for(let G of this.nearby)q>=G.x0-.46&&q<=G.x1+.46&&$>=G.y0-.46&&$<=G.y1+.46&&G.z>H-.52&&(W=!1);let Y=new Set;do{let q=f[w++][1],$=e.pose.body[q],G=[B[0]+Fn(U)*$[0]-$n(U)*$[1],B[1]+$n(U)*$[0]+Fn(U)*$[1]],j=this.choose(q,x[q],G,F,P,A,b(M),b(C)-b(M));j?R.push(j):W=!1,Y.add(q)}while(w<f.length&&f[w][0]-M<1e-4);if(W){let q=[],$=R.map(ie=>({from:ie.from,end:ie.to,peak:ie.peak}));for(let ie=0;ie<=8&&W;ie++)for(let ge=0;ge<R.length;ge++){let De=q[ge]=po($[ge],ie/8,q[ge]||[]);for(let $e=0;$e<ge;$e++)hs(q[$e],De)<.29&&(W=!1);for(let $e of s)!Y.has($e)&&hs(x[$e],De)<.29&&(W=!1)}let G=[];for(let ie of s)if(!Y.has(ie)){let ge=x[ie];this.check(ie,ge,P,b(C))||(W=!1);for(let De of[.25,.5,.75]){let $e=y(M+De*u);$e.push(H),this.check(ie,ge,$e,b(M+De*u))||(W=!1)}G.push(ka(ge[1]-P[1],ge[0]-P[0]))}G.sort((ie,ge)=>ie-ge),wi(...G.map((ie,ge)=>(G[ge+1]??G[0]+2*Math.PI)-ie))>Math.PI-.03&&(W=!1)}if(!W){this.distance=M*p,this.speed=Yi(p,Math.sqrt(1.8*wi(0,this.distance-.11))),this.reason=this.speed<.01?"No safe step":"Checking ahead";break}for(let q of R)x[q.i]=q.to,q.time=M,this.next[q.i]??=q,q.path=Array.from({length:17},($,G)=>po({from:q.from,end:q.to,peak:q.peak},G/16,[])),this.preview.push(q);this.distance=C*p}let T=this.preview.slice(0,8);T.some(w=>w.to[2]>w.from[2]+.24)?this.status="Stepping up":T.some(w=>w.to[2]<w.from[2]-.24)?this.status="Stepping down":T.some(w=>w.raised)&&(this.status="On top"),!this.speed&&this.reason&&(this.status=this.reason)}plan(e,t,n,r,s,c){let[l,u]=e.q,h=s,p=r?c.speed:n,f=r?t.route:[[l,u],[l+21*Fn(h),u+21*$n(h)]];if(this.forecast(e,f,p),this.rerouted=!1,!this.reason||this.distance>3.15||f.length<2||p<.05||e.active.length<6)return;let m=w=>({preview:this.preview,next:this.next,status:this.status,speed:this.speed,reason:this.reason,distance:this.distance,route:w}),g=m(f),x=ka(f[1][1]-u,f[1][0]-l),b=hs(f[0],f[1]),y=Yi(p,e.mode==="climb"&&e.mask===255?.7:.35);for(let w of r?[0,.85,-.85,1.7,-1.7]:[0]){let M=f;if(w){if(b<4.7)continue;let R=Yi(b*.48,3.8),C=[l+R*Fn(x)-w*$n(x),u+R*$n(x)+w*Fn(x)],O=Yi(b,R+3),F=[l+O*Fn(x)-w*$n(x),u+O*$n(x)+w*Fn(x)];if(!t.segment(f[0],C,3.36)||!t.segment(C,F,3.36)||!t.segment(F,f[1],3.36))continue;M=[f[0],C,F,...f.slice(1)]}if(this.forecast(e,M,w?y:y*.69),(this.distance>g.distance+.24||!this.reason&&g.reason)&&(g=m(M)),!g.reason||g.distance>6)break}let{route:v,...T}=g;Object.assign(this,T),v!==f&&(t.route=v,t.status="Foot detour",this.rerouted=!0,t.angle=c.angle=ka(v[1][1]-u,v[1][0]-l)),this.reason&&this.distance<.4&&(this.speed=0),this.speed||(this.status="No safe step")}anchor(e,t){let n=this.next[t];if(!n)return null;let r=[n.to[0]+e.X-e.q[0],n.to[1]+e.Y-e.q[1],n.to[2]];return r.peak=n.peak,r}};var{sin:Ti,cos:Un,sqrt:ms,acos:Ay,asin:Md,atan2:Ei,min:Yn,max:fn,abs:qt,PI:Br}=Math,Zi=.32,go=2.04,fs=1.71,wd=2.53,gs=.052,Sh=2*Br,za=.95,Ln=Array.from({length:8},(i,e)=>(e+.5)*Br/4),Zn=Ln.map(Un),Jn=Ln.map(Ti),Cy=i=>[0,1,2,3,4,5,6,7].filter(e=>i>>e&1),ds=(i,e,t)=>Yn(t,fn(e,i)),Ai=(i,e)=>ms(i*i+e*e),ps=i=>i-Sh*Math.floor(i/Sh+.5),Ry=i=>i*i*i*(10+i*(-15+6*i)),Ci=([i,e],t)=>[Un(t)*i-Ti(t)*e,Ti(t)*i+Un(t)*e],bh=(i,e)=>[i*Un(e),i*Ti(e)],Ed=(i,e)=>i*i+e*e,Ba=()=>new Float64Array(8),Py=(i,e)=>{if(!Number.isInteger(i)||i<0||i>255)throw Error("Attachment mask outside 0 through 255");let t=Cy(i),n=t.length,r=e.course??0,s=e.yaw??r,c=e.duty??(e.mode==="gallop"?.4:.44),l=e.period??(e.mode==="gallop"?.846:.88),u=e.speed??2.4,h=e.stride??qt(u)*l*c,p=e.height??3.1,f=e.heave??.12,m=e.lift??.18,g=e.reserve??.055;if(!Number.isFinite(r+s+h+c+p+f+m+g)||f<0||h<0||p<=0||c<=0||c>1||m<0||g<0||g>.45)throw Error("Invalid stance envelope");let x=(1-ms(1-4*ms((1-c)/30)))/2,b=.5+((1-c)*x-Ry(x))/c;return{active:t,n,mask:i,course:r,yaw:s,stride:h,duty:c,ext:b,height:p,heave:f,lift:m,reserve:g,range:Iy(p,m,f,g)}};function _o(i,e){let t=ds(.07+.52*(i-2.85),-.64,1.1),n=-ms(wd*wd-t*t),r=i-t,s=e-n,c=(r*r+s*s-go*go-fs*fs)/(2*go*fs),l=-Ay(ds(c,-1,1)),u=Ei(s,r)-Ei(fs*Ti(l),go+fs*Un(l)),h=Ei(n,t)-u-l,p=Yn(u+.6,2.05-u,l+2.95,-.11-l,h+2.8,.75-h);return qt(c)>1&&(p=Yn(p,1-qt(c))),{p:u,k:l,a:h,gap:p}}var mo=new Map;function Iy(i,e,t,n){let r=[i,e,t,n].join("/");if(mo.has(r))return mo.get(r);let s=u=>{for(let h=0;h<9;h++)if(_o(u,gs-i-t+(e+2*t)*h/8).gap<n+1e-4)return!1;return!0},c=u=>{let h=2.65,p=u;for(let f=0;f<17;f++){let m=.5*(h+p);s(m)?h=m:p=m}return h},l=s(2.65)?[c(.92),c(5.89)]:[1/0,-1/0];return mo.size>40&&mo.clear(),mo.set(r,l),l}function Dy(i,e){let t=go*Un(e.p),n=fs*Un(e.p+e.k),r=Un(e.p+e.k+e.a);return((1.75+3.25)*t+3*(t+.5*n)+2.5*(t+n)+2.5*(t+n+1.235*r)+.875*i)/15.625}function Td(i,e,t){let n=0,r=0;for(let s of i){let c=e[s][0]-Zi*Zn[s],l=e[s][1]-Zi*Jn[s],u=Ai(c,l),h=Dy(u,_o(u,t))/u;n+=Zi*Zn[s]+h*c,r+=Zi*Jn[s]+h*l}return[n/(8+i.length),r/(8+i.length)]}function Fy(i){let{active:e,n:t,height:n}=i,r=[],s=Sh/t,c=e.reduce((f,m,g)=>f+Ln[m]-g*s,0)/t,l=e.map((f,m)=>c+m*s),u=e.map((f,m)=>t===4?.5*(Ln[f]+Ln[e[(m+2)%4]]+(m>=2?Br:-Br)):Ln[f]);function h(f,m,g,x){let b=e.map((R,C)=>Ln[R]+g*((1-x)*u[C]+x*l[C]-Ln[R])),y=Ln.map(R=>bh(3.17,R)),v=Ba(),T=Ba(),w=0,M=0;for(let R=0;R<4;R++){for(let C=0;C<t;C++){let O=e[C];y[O]=[m*Un(b[C])+w,m*Ti(b[C])+M]}if(g===0)break;[w,M]=Td(e,y,gs-n)}for(let R of e){let[C,O]=y[R],F=C*Zn[R]+O*Jn[R]-Zi,P=O*Zn[R]-C*Jn[R];v[R]=Ai(F,P),T[R]=Ei(P,F)}r.push({name:f,radii:v,angle:T})}if(i.supplied){let f=Ba(),m=Ba();for(let g of e){let[x,b]=i.supplied[g],y=x*Zn[g]+b*Jn[g]-Zi,v=b*Zn[g]-x*Jn[g];f[g]=Ai(y,v),m[g]=Ei(v,y)}return[{name:"current",radii:f,angle:m}]}let p=3.17-.04*(8-t);return h("radial",p,0,0),t>=3&&t<8&&(h("spread",p,1,1),h("balanced",p,.68,1),h("moderate",p,.4,1)),t===4&&(h("paired",p,1,0),h("paired wide",3.3,1,.33),h("paired even",p,1,.58)),r}function Ly(i,e,t){let{active:n,range:[r,s],stride:c,ext:l,reserve:u}=i,h=za-u,p=Ti(h),f=Un(h),m=c*l,g=Un(t),x=-Ti(t),b=Ln.map(M=>bh(3.17,M)),y=1/0,v=1/0,T=0,w=0;for(let M of n){let R=g*Zn[M]+x*Jn[M],C=x*Zn[M]-g*Jn[M],O=e.radii[M],F=qt(p*R+f*C),P=qt(p*R-f*C),A=e.angle[M],B=Md(ds((m+.018)*F/O,0,1))-h,U=h-Md(ds((m+.018)*P/O,0,1)),H=i.supplied?A:B<U?ds(A,B,U):0;w+=(H-A)**2;let W=Un(H)*O,Y=Ti(H)*O,q=W*R+Y*C,$=W*C-Y*R,G=qt(q);v=Yn(v,za-qt(Ei(Y+m*C,W+m*R)),za-qt(Ei(Y-m*C,W-m*R))),y=Yn(y,(p*W+f*Y)/fn(1e-10,F),(p*W-f*Y)/fn(1e-10,P)),O<r||O>s?y=-1:(y=Yn(y,ms(fn(0,s*s-$*$))-G),qt($)<r&&(y=Yn(y,G-ms(r*r-$*$)))),b[M]=[(W+Zi)*Zn[M]-Y*Jn[M],(W+Zi)*Jn[M]+Y*Zn[M]];let j=_o(Ai(W-m*R,Y-m*C),gs-i.height),ie=_o(Ai(W+m*R,Y+m*C),gs-i.height),ge=Ei(Y+m*C,W+m*R)-Ei(Y-m*C,W-m*R);T+=30*ge**2+240*(ie.p-j.p)**2+120*(ie.k-j.k)**2+60*(ie.a-j.a)**2}return{body:b,maxStride:fn(0,y/l),hip:v,effort:T/fn(1,i.n),retarget:w}}function Uy(i,e,[t,n]){if(i.length<3)return 0;let r=i.map(h=>e[h]).sort((h,p)=>h[0]-p[0]||h[1]-p[1]),s=[],c=(h,p)=>{for(;s.length>=p+2;){let f=s[s.length-2],m=s[s.length-1];if((m[0]-f[0])*(h[1]-f[1])-(m[1]-f[1])*(h[0]-f[0])>1e-9)break;s.pop()}s.push(h)};for(let h of r)c(h,0);let l=s.length-1;for(let h=r.length-2;h>=0;h--)c(r[h],l);let u=1/0;for(let h=1;h<s.length;h++){let p=s[h-1],f=s[h],m=f[0]-p[0],g=f[1]-p[1];u=Yn(u,(m*(n-p[1])-g*(t-p[0]))/fn(1e-8,Ai(m,g)))}return u}function Ny(i,e,t){let{stride:n,active:r,n:s,height:c}=i,l=Ly(i,e,t),{body:u,maxStride:h,hip:p,effort:f}=l,m=Td(r,u,gs-c),g=Uy(r,u,m),x=u.map(U=>Ci(U,t)),[b,y]=Ci(m,t),v=10,T=0,w=0,M=0,R=0,C=0;for(let U=0;U<s;U++){let H=r[U],[W,Y]=x[H],q=W-b,$=Y-y;if(s===4){let G=r[(U+2)%4],[j,ie]=x[G],ge=(j-W)*$-(ie-Y)*q,De=fn(.01,Ai(j-W,ie-Y));R=fn(R,qt(ge)/De),C+=Ed(q+j-b,$+ie-y)/16,M+=Ed(qt(q)-2.28,qt($)-1.9)/4,w|=1<<(q>0?1:0)+($>0?2:0)}if(s===3){let[G,j]=x[r[(U+1)%s]];T+=qt(j-Y)/fn(.01,Ai(G-W,j-Y))}for(let G=0;G<U;G++){let[j,ie]=x[r[G]],ge=qt(Y-ie),De=qt(W-j);v=Yn(v,Ai(ge,fn(0,De-2*n*i.ext)))}}let O=ps(t+i.course-i.yaw),F=ps(i.yaw+O),P=s===4?1.35:s===3?1.08:1.55,A=fn(0,n-h),B=-.072*qt(O)-.0018*f-.04*l.retarget+.28*Yn(.66,p)+.115*Yn(h-n,1)-1.4*fn(0,P-g)**2-8*fn(0,.26-g)-12*fn(0,.37-v)**2-10*A-4*fn(0,i.reserve-p)-(s===4?3.4*R**2+.7*C+.3*M+(w===15?0:.4):0)+(s===3?.75*T:0);return{yaw:F,offset:ps(t),turn:O,body:u,travel:x,com:m,margin:g,maxStride:h,clearance:v,lineGap:R,quadrants:s===4&&w===15,effort:f,score:B,template:e.name}}function Oy(i,e){let{stride:t,active:n,height:r,lift:s,heave:c,ext:l}=i,u=1/0,h=-1;for(let p of n){let[f,m]=e.body[p],g=Zn[p]*f+Jn[p]*m-Zi,x=Zn[p]*m-Jn[p]*f,b=Un(Ln[p]+e.offset),y=-Ti(Ln[p]+e.offset);for(let v=0;v<=16;v++){let T=t*l*(v/8-1),w=g+b*T,M=x+y*T,R=Ai(w,M),C=za-qt(Ei(M,w));for(let O=0;O<=8;O++)C=Yn(C,_o(R,gs-r-c+(s+2*c)*O/8).gap);C<u&&(u=C,h=p)}}return{minJoint:u,limitingLeg:h}}function Mh(i,e={}){let t=Py(i,e),{active:n,n:r,stride:s,course:c,yaw:l,reserve:u}=t;t.supplied=e.body;let h=ps(l-c),p=r===4?[1<<n[0]|1<<n[2],1<<n[1]|1<<n[3]]:[];if(r<3){let w=Ln.map(M=>bh(3.17,M));return{mask:i,yaw:ps(l),course:c,offset:h,turn:0,stride:s,body:w,travel:w.map(M=>Ci(M,h)),world:w.map(M=>Ci(M,l)),pairs:p,score:0,margin:0,lineGap:0,clearance:0,maxStride:0,minJoint:0,effort:0,feasible:!1,com:[0,0],limitingLeg:-1,ranking:[],template:"hold"}}let f=Fy(t),m=[];function g(w){let M;for(let R of f){let C=Ny(t,R,w);(!M||C.score>M.score)&&(M=C)}m.push(M)}if(g(h),!e.fixed){let w=ds(e.steps??24,4,72);for(let M=0;M<w;M++){let R=ps(M*Br/w-h);qt(R)>Br/2&&(R-=Math.sign(R)*Br),qt(R)>1e-7&&g(h+R)}}let x=m[0];m.sort((w,M)=>M.score-w.score);let b=m[0],y=Oy(t,b),v=m.map(({yaw:w,offset:M,turn:R,score:C,maxStride:O,margin:F,lineGap:P,clearance:A,effort:B,template:U})=>({yaw:w,offset:M,turn:R,score:C,maxStride:O,margin:F,lineGap:P,clearance:A,effort:B,template:U})),T=y.minJoint>=u-1e-6&&b.margin>.06&&b.clearance>.22&&b.maxStride>=s-1e-5;return{...b,...y,mask:i,course:c,stride:s,pairs:p,world:b.body.map(w=>Ci(w,b.yaw)),feasible:T,ranking:v,gain:b.score-x.score}}var{min:Id,max:Pi,abs:Ad,sqrt:Va,PI:ky}=Math,Cd=2*ky,ii=9.81,Rd=6,Dd=24,dn=i=>new Float64Array(i),By=[3,7,13,40,40,18],zy=[.45,.48,.45,1,1,.45];var Vy=[0,0,1],Fd=(i,e)=>{if(!Number.isFinite(i))throw new Error("MPC requires finite "+e);return i};function _s(i,e){if(!i||i.length!==6)throw new Error("MPC expects six "+e);for(let t=0;t<6;t++)Fd(i[t],e)}function Ri(i,e){if(!(i>=0&&Number.isFinite(i)))throw new Error("MPC requires nonnegative finite "+e);return i}function Hy({p:i,v:e,mass:t,inertia:n,targets:r,contacts:s,h:c=.06,mu:l=.78,cap:u=3200,effort:h=.005,wp:p=By,wv:f=zy,terminal:m=1.5}){let g=r?.length;if(!g||g!==s?.length)throw new Error("MPC requires one target per contact interval");if(!Number.isInteger(g)||g>512)throw new Error("Invalid horizon");if(!(t>0&&c>0&&Number.isFinite(t+c)))throw new Error("Invalid mass or step");if(!n||n.length!==3||!n.every(ie=>ie>0&&Number.isFinite(ie)))throw new Error("Expected three positive world inertias in kg m^2");_s(i,"initial positions"),_s(e,"initial velocities"),_s(p,"position weights"),_s(f,"velocity weights"),Ri(m,"terminal weight"),Ri(h,"effort"),Ri(u,"force cap"),Ri(l,"friction");for(let ie=0;ie<6;ie++)Ri(p[ie],"position weight"),Ri(f[ie],"velocity weight");let x=t*ii,b=c*c,y=.5*b,v=x/n[0],T=x/n[1],w=x/n[2],M=dn(12*(g+1)),R=dn(M.length),C=dn(12),O=new Int32Array(8*g),F=new Int32Array(g+1),P=new Uint8Array(g),A=dn(Dd*g),B=dn(A.length),U=dn(8*g),H=dn(U.length),W=dn(U.length),Y=dn(U.length),q=dn(3),$=dn(6);R.set(i,0),R.set(e,6),M.set(i,0),M.set(e,6);let G=0,j=0;for(let ie=0;ie<g;ie++){let ge=(ie+1)*12,De=r[ie];_s(De.p,"positions"),_s(De.v,"velocities"),M.set(De.p,ge),M.set(De.v,ge+6),M[ge+5]-=Cd*Math.round((M[ge+5]-M[ge-7])/Cd);for(let ce=0;ce<3;ce++)q[ce]=.5*(M[ge-12+ce]+M[ge+ce]);let $e=g-ie,at=b*b*($e*(4*$e*$e-1)/12+(m-1)*($e-.5)**2),rt=b*($e+m-1);for(let ce=0;ce<6;ce++)$[ce]=at*p[ce]+rt*f[ce];let le=ii*ii*($[0]+$[1]+$[2]);for(let ce=0;ce<8;ce++){let be=s[ie][ce];if(!be)continue;let We=be.p??be,Ce=be.normal??Vy,de=8*ie+ce,Pe=3*de,X=Ri(be.fraction??1,"contact fraction");if(X>1)throw new Error("Contact fraction exceeds one");if(U[de]=Ri(be.cap??u,"force cap")*X/x,!U[de])continue;H[de]=Ri(be.mu??l,"friction"),W[de]=h*Ri(be.cost??1,"load penalty");let st=Va(Ce[0]**2+Ce[1]**2+Ce[2]**2);if(!(st>0&&Number.isFinite(st)))throw new Error("Bad contact normal");for(let ke=0;ke<3;ke++)B[Pe+ke]=Ce[ke]/st,A[Pe+ke]=Fd(We[ke]-q[ke],"contact position");let He=A[Pe]**2,je=A[Pe+1]**2,Be=A[Pe+2]**2,Ct=v*v*$[3]*(je+Be)+T*T*$[4]*(He+Be)+w*w*$[5]*(He+je);Y[de]=Pi(1e-8,W[de]+(le+Ct)/3),O[G++]=de,P[ie]|=1<<ce}F[ie+1]=G,P[ie]&&j++}return{N:g,h:c,h2:b,hh:y,mg:x,sx:v,sy:T,sz:w,target:M,state:R,lambda:C,active:O,edge:F,mask:P,r:A,normal:B,C:U,Mu:H,e:W,D:Y,total:G,stanceSteps:j,wp:p,wv:f,terminal:m}}function wh(i,e,t){let{N:n,h:r,hh:s,sx:c,sy:l,sz:u,state:h,target:p,lambda:f,active:m,edge:g,r:x,e:b,wp:y,wv:v,terminal:T}=i,w=0;for(let M=0;M<n;M++){let R=0,C=0,O=-1,F=0,P=0,A=0;for(let W=g[M];W<g[M+1];W++){let Y=m[W],q=3*Y,$=e[q],G=e[q+1],j=e[q+2],ie=x[q],ge=x[q+1],De=x[q+2];R+=$,C+=G,O+=j,F+=ge*j-De*G,P+=De*$-ie*j,A+=ie*G-ge*$,w+=b[Y]*($*$+G*G+j*j)}let B=M*12,U=B+12,H=M+1===n?T:1;f[0]=ii*R,f[1]=ii*C,f[2]=ii*O,f[3]=c*F,f[4]=l*P,f[5]=u*A;for(let W=0;W<Rd;W++){let Y=B+W,q=U+W,$=f[W];h[q]=h[Y]+r*h[Y+6]+s*$,h[q+6]=h[Y+6]+r*$;let G=h[q]-p[q],j=h[q+6]-p[q+6];w+=H*(y[W]*G*G+v[W]*j*j)}}if(!t)return .5*w;t.fill(0),f.fill(0);for(let M=n-1;M>=0;M--){let R=12*(M+1),C=M+1===n?T:1;for(let H=0;H<Rd;H++){let W=R+H;f[H]+=C*y[H]*(h[W]-p[W]),f[H+6]+=C*v[H]*(h[W+6]-p[W+6])}let O=ii*(s*f[0]+r*f[6]),F=ii*(s*f[1]+r*f[7]),P=ii*(s*f[2]+r*f[8]),A=c*(s*f[3]+r*f[9]),B=l*(s*f[4]+r*f[10]),U=u*(s*f[5]+r*f[11]);for(let H=g[M];H<g[M+1];H++){let W=m[H],Y=3*W,q=x[Y],$=x[Y+1],G=x[Y+2],j=b[W];t[Y]=O+B*G-U*$+j*e[Y],t[Y+1]=F+U*q-A*G+j*e[Y+1],t[Y+2]=P+A*$-B*q+j*e[Y+2]}for(let H=0;H<6;H++)f[H+6]+=r*f[H]}return .5*w}function Eh(i,e,t,n,r,s,c,l){let u=s[e],h=s[e+1],p=s[e+2],f=t*u+n*h+r*p,m=t-f*u,g=n-f*h,x=r-f*p,b=Va(m*m+g*g+x*x),y=Id(l,Pi(0,b<=c*f?f:(f+c*b)/(1+c*c))),v=b>c*y?c*y/b:1;i[e]=u*y+m*v,i[e+1]=h*y+g*v,i[e+2]=p*y+x*v}function Pd(i,e,t,n,r){let{active:s,total:c,D:l,normal:u,Mu:h,C:p}=i;for(let f=0;f<c;f++){let m=s[f],g=m*3,x=1/(r*l[m]);Eh(n,g,e[g]-x*t[g],e[g+1]-x*t[g+1],e[g+2]-x*t[g+2],u,h[m],p[m])}}function Gy(i,e){let{N:t,h:n,mg:r,normal:s,Mu:c,C:l,active:u,total:h,edge:p,stanceSteps:f,target:m}=i,g=dn(i.r.length),x=e&&e.length===g.length?e:null,b=1/(Pi(f,1)*ii*n),y=(m[12*t+6]-m[6])*b,v=(m[12*t+7]-m[7])*b,T=(m[12*t+8]-m[8]+t*n*ii)*b;for(let w=0;w<t;w++)for(let M=p[w];M<p[w+1];M++){let R=u[M],C=3*R,O=1/(p[w+1]-p[w]);x&&Number.isFinite(x[C]+x[C+1]+x[C+2])&&(x[C]||x[C+1]||x[C+2])?Eh(g,C,x[C]/r,x[C+1]/r,x[C+2]/r,s,c[R],l[R]):Eh(g,C,O*y,O*v,O*T,s,c[R],l[R])}return g}function Wy(i,e,t){let{normal:n,Mu:r,C:s,active:c,total:l}=i,u=0;for(let h=0;h<l;h++){let p=c[h],f=3*p,m=t[f],g=t[f+1],x=t[f+2],b=n[f],y=n[f+1],v=n[f+2],T=b*m+y*g+v*x,w=Va((m-T*b)**2+(g-T*y)**2+(x-T*v)**2);u+=m*e[f]+g*e[f+1]+x*e[f+2]-s[p]*Id(0,T-r[p]*w)}return Pi(0,u)}function Ld(i){let e=Hy(i),{N:t,total:n,active:r,D:s}=e,c=t*Dd,l=i.iterations??24;if(!Number.isInteger(l)||l<0||l>5e4)throw new Error("Invalid iteration count");let u=Gy(e,i.warm),h=dn(c),p=dn(c),f=dn(c),m=u.slice(),g=dn(c),x=wh(e,u,h),b=Pi(1,n*.9),y=1,v=1,T=0;g.set(h);for(let C=0;n&&C<l;C++){let O=1/0,F=0;for(let H=0;H<14;H++){Pd(e,m,g,p,b),O=wh(e,p,f),v++;let W=0,Y=0;F=0;for(let q=0;q<n;q++){let $=r[q],G=$*3,j=s[$];for(let ie=G;ie<G+3;ie++){let ge=p[ie]-m[ie];Y+=j*ge*ge,W+=ge*(f[ie]-g[ie]),F=Pi(F,Ad(p[ie]-u[ie]))}}if(W>b*Y+1e-21)b=Pi(b*1.05,1.1*W/Y);else if(O>x+1e-12&&y!==1)y=1,m.set(u),g.set(h);else break}if(!(O<=x+1e-11))break;T++;let P=.5*(1+Va(1+4*y*y)),A=(y-1)/P;for(let H=0;H<c;H++)m[H]=p[H]+A*(p[H]-u[H]),g[H]=f[H]+A*(f[H]-h[H]);let B=u;u=p,p=B;let U=h;if(h=f,f=U,x=O,y=P,b=Pi(.05,.88*b),F<1e-11)break}x=wh(e,u,h),v++,Pd(e,u,h,p,b);let w=Wy(e,u,h)/t,M=0;for(let C=0;C<c;C++)M=Pi(M,Ad(p[C]-u[C])),u[C]*=e.mg;let R=x/t;if(!Number.isFinite(R+M+w))throw new Error("Non-finite contact solution");return{forces:u,score:R,res:M,gap:w,lower:Pi(0,R-w),iterations:T,calls:v,gate:e.mask,h:e.h,state:e.state}}var{min:Ud,max:Xy}=Math,qy=i=>i-Math.floor(i);function $y(i,e,t,n){if(!e.length)return;let r=9.81,s=i.d.subtree_com,c=i.ax/r,l=i.ay/r,u=e.reduce((x,b)=>x+i.fit[b][2],0)/e.length,h=s[5]-u,p=s[3]-h*c,f=s[4]-h*l,m=e.slice(),g;for(;;){let x=m.length,b=0,y=0;for(let F of m)b+=i.fit[F][0]/x,y+=i.fit[F][1]/x;let v=.01,T=.01,w=0;for(let F of m){let P=i.fit[F][0]-b,A=i.fit[F][1]-y;v+=P*P,w+=P*A,T+=A*A}let M=v*T-w*w,R=((p-b)*T-(f-y)*w)/M,C=((f-y)*v-(p-b)*w)/M;g=m.map(F=>1/x+R*(i.fit[F][0]-b)+C*(i.fit[F][1]-y));let O=Ud(...g);if(O>=0||x===1)break;m.splice(g.indexOf(O),1)}m.forEach((x,b)=>{let y=Ud(3200,Xy(0,g[b])*i.mass*r),v=n+3*x;t[v]=y*c,t[v+1]=y*l,t[v+2]=y})}function Nd(i){let e=performance.now(),t=i.p,n=t.T/12,r=new Uint8Array(12),s=new Float64Array(288);for(let c=0;c<12;c++){let l=[];for(let u of i.active){let h=i.air[u],p=h?h.start+h.dur-i.t:0,f=i.moving?qy(t.phase[u]+t.duty-i.phase)*t.T:1/0;i.moving&&!h&&f>t.T-.00201&&(f=0),h&&f<p&&(f+=t.T);let m=c*n;m+1e-8<p||m>=f&&m<f+t.T*(1-t.duty)||(r[c]|=1<<u,l.push(u))}$y(i,l,s,24*c)}i.plan={classic:!0,p:t,gate:r,forces:s,h:n,lead:0,score:0,iterations:0},i.lastMS=performance.now()-e,i.next=i.tick+20,i.reselect=!1,i.solved++}var{sin:on,cos:pn,atan2:Ph,asin:Od,hypot:vs,min:yn,max:Nn,abs:ri,PI:kd,sqrt:sE}=Math,Yy=2*kd,Th=i=>i*i*i*(10+i*(-15+6*i)),Ah=i=>i-Math.floor(i),Jt=i=>Ph(on(i),pn(i)),ys=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],Zy=[12e4,21e4,167e3,1e5],Jy=[6e3,14500,10300,5200],Ch=i=>Ph(2*(i[3]*i[6]+i[4]*i[5]),1-2*(i[5]*i[5]+i[6]*i[6])),Rh=i=>new Float64Array(i),vo=(i,e,t)=>[i*pn(t)-e*on(t),i*on(t)+e*pn(t)],Ha=(i,e,t)=>i+ut(e-i,-t,t),jy=()=>0;function zr(i,e){let t=hn(i).length,n=e.mode||"run",r=e.speed??2.4,[s,c,l,u]=gh(n,t,r,i,e),h=e.course??0,p=e.assist&&e.auto!==!1&&i===189&&!ur(n),f=e.yaw??0,m=p?f+.5*Jt(2*(h-f)):f,g={mode:n,speed:r,course:h,yaw:m,fixed:e.auto===!1||p,period:e.T??s,duty:e.duty??c,lift:e.lift??l,height:e.hipHeight??bi,heave:e.amp??u},x=Mh(i,g);if(n==="strider"&&e.compact&&t===3){let b=x.body.map(([v,T])=>[v*.865,T*.865]),y=Mh(i,{...g,body:b,fixed:!0,yaw:x.yaw});y.feasible&&(x={...y,body:b,template:"compact tripod"},x.world=b.map(v=>Ci(v,x.yaw)),x.travel=b.map(v=>Ci(v,x.yaw-h)))}return e.basic&&(x.body=un.map(b=>[(e.radius||3.17)*pn(b),(e.radius||3.17)*on(b)]),x.world=x.body.map(b=>Ci(b,x.yaw)),x.travel=x.body.map(b=>Ci(b,x.yaw-h))),x}var Ga=class extends La{constructor(e,t={}){let n={mode:"run",mask:255,speed:2.4,auto:!0,yaw:0,course:0,...t},r=zr(n.mask,n);super(e,n.mask,r.body,{...n,course:void 0,yaw:r.yaw}),this.opts=n,this.pose=r,this.course=n.course,this.ground=n.world?.height||jy,this.mode=n.mode,this.target=n.speed,this.tick=0,this.phase=0,this.cycles=0,this.ang=this.heading=r.yaw,this.rotSpeed=0,this.X=this.q[0],this.Y=this.q[1],this.vx=this.vy=this.ax=this.ay=0,this.zbase=this.q[2],this.zvel=0,this.dest=r.world.map(([s,c])=>[s+this.X,c+this.Y,this.ground(s+this.X,c+this.Y)+Mt]),this.air=Array(8).fill(null),this.ref=this.q.slice(7),this.rate=Rh(32),this.buf2=new e.DoubleBuffer(this.m.nv),this.acc=Rh(this.m.nv),this.totalClipped=this.totalOff=this.flights=this.offTicks=this.guards=this.solved=this.iterations=0,this.prevContact=!!this.contacts,this.jmin=1/0,this.breach=0,this.posWork=this.negWork=this.u2=0,this.lastMS=0,this.plan=null,this.afterDrop=0,this.guard=!1,this.load=0,this.setup()}destroy(){this.buf2.delete(),super.destroy()}get actualYaw(){return Ch(this.q)}get tilt(){return 2*Od(yn(1,vs(this.q[4],this.q[5])))}setup(){let e=this.opts;this.choices=fd(this.mask,this.pose,this.mode,this.target,e),this.p=this.choices[e.index||0]||this.choices[0],this.next=0,this.reselect=!0,this.plan=null,this.heading=this.ang+Jt(this.pose.yaw-this.ang),this.cap=e.guard===!1?6:yn(6,.94*(this.pose.maxStride||2.1)/(this.p.T*this.p.duty)),ls(this.mode)&&(this.cap=yn(this.cap,uo(this.mode))),ur(this.mode)&&(this.cap=yn(this.cap,this.active.length===8?uo(this.mode):.35)),this.active.length<3&&(this.cap=0)}command(e={}){Object.assign(this.opts,e),this.mode=this.opts.mode,this.target=this.opts.speed,this.course=this.opts.course,this.pose=zr(this.mask,{...this.opts,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()}release(e){let t=e&this.mask;if(t===this.mask)return;this.build(t),this.buf2.delete(),this.buf2=new this.M.DoubleBuffer(this.m.nv),this.acc=Rh(this.m.nv);for(let r=0;r<8;r++)t>>r&1||(this.air[r]=null);this.u.fill(0),this.afterDrop=this.tick,this.prevContact=!!this.contacts,this.offTicks=0;let n={};this.opts.recover&&(this.active.length===3&&(n.mode="bound"),this.active.length===4&&(n.mode="trot")),this.command(n)}detach(e){this.release(this.mask&~(1<<e))}bounce(e,t){let n=e.amp*Th(yn(1,vs(this.vx,this.vy)/2.4)),r=Yy*e.freq,s=r*(t-e.mid);return[-n*pn(s),n*r/e.T*on(s)]}legAnchor(e,t,n=0){if(this.crossing){let f=this.crossing.anchor(this,e);if(f)return f;let m=this.dest[e].slice();return m.unsafe=!0,m}let r=this.ang+t*this.rotSpeed,s=this.pose.body[e],c=vo(s[0],s[1],r),l=ut(this.target*pn(this.course)-this.vx,-ri(this.ax)*t,ri(this.ax)*t),u=ut(this.target*on(this.course)-this.vy,-ri(this.ay)*t,ri(this.ay)*t),h=this.X+c[0]+t*(this.vx+.5*l)+pn(this.course)*n,p=this.Y+c[1]+t*(this.vy+.5*u)+on(this.course)*n;if(this.survey){let f=this.q[0]-this.X,m=this.q[1]-this.Y,[g,x,b,y]=this.survey.foot(h+f,p+m),v=[g-f,x-m,b+Mt];return y===!1&&(v.unsafe=!0),v}return[h,p,this.floor(h,p)+Mt]}floor(e,t){return this.ground(e+this.q[0]-this.X,t+this.q[1]-this.Y)}solveFor(e,t=0,n=20){let{q:r,v:s,ang:c,phase:l,X:u,Y:h,vx:p,vy:f,ax:m,ay:g,rotSpeed:x}=this,b=e.T/12,y=[],v=[],T=this.moving,w=c+Jt(Ch(r)-c),M=Ph(2*(r[3]*r[4]+r[5]*r[6]),1-2*(r[4]**2+r[5]**2)),R=Od(ut(2*(r[3]*r[5]-r[6]*r[4]),-1,1)),C=vo(s[3],s[4],w),O=[u,h,r[2],...vo(M,R,w),w],F=[s[0],s[1],s[2],...C,s[5]],P=new Uint8Array(12),A=Array(8);for(let q of this.active){let $=this.air[q],G=$?Nn(0,$.start+$.dur-this.t):0,j=T?Ah(e.phase[q]+e.duty-l)*e.T:1/0;$&&j<G&&(j+=e.T),!$&&j>=e.T-_t-1e-5&&T&&(j=0);let ie=j+e.T*(1-e.duty);A[q]={land:G,lift:j,at:ie,now:$?$.end:this.dest[q],next:T?this.legAnchor(q,ie+e.T*.5*e.duty,t):this.dest[q]}}for(let q=0;q<12;q++){let $=Array(8).fill(null),G=q*b,j=G+b;for(let De of this.active){let{land:$e,lift:at,at:rt,now:le,next:ce}=A[De];if(!q&&($e>1e-8||at===0))continue;let be=Nn(0,yn(at,j)-Nn(G,$e)),We=Nn(0,j-Nn(G,rt)),Ce=yn(1,(be+We)/b);if(Ce<1e-6)continue;let de=be?le:ce,Pe=vs(de[0]-u-G*p,de[1]-h-G*f);if($[De]={p:de,cap:yn(3200,9400/Nn(2,Pe-.32)),fraction:Ce},this.world.asset&&!this.crossing){let[X,st]=de,He=ut(5*(this.floor(X+.1,st)-this.floor(X-.1,st)),-.5,.5),je=ut(5*(this.floor(X,st+.1)-this.floor(X,st-.1)),-.5,.5);$[De].normal=[-He,-je,1]}P[q]|=1<<De}let[ie,ge]=this.bounce(e,l+j/e.T);y.push($),v.push({p:[u+j*p+.5*j*j*m,h+j*f+.5*j*j*g,this.zbase+ie+this.zvel*j,0,0,c+j*x],v:[p+j*m,f+j*g,ge+this.zvel,0,0,x]})}let B=[12,12,20],U=this.d,H=this.m;for(let q=2;q<2+3*this.active.length;q++){let $=U.xipos[3*q]-r[0],G=U.xipos[3*q+1]-r[1],j=U.xipos[3*q+2]-r[2],ie=H.body_mass[q];B[0]+=ie*(G*G+j*j+.24),B[1]+=ie*($*$+j*j+.24),B[2]+=ie*($*$+G*G+.24)}let W=Ld({h:b,mass:this.mass,inertia:B,mu:.78,p:O,v:F,contacts:y,targets:v,iterations:n});this.iterations++;let Y=A.reduce((q,$)=>q+($?.next?.unsafe?1:0),0);return{...W,h:b,gate:P,lead:t,p:e,misses:Y}}optimize(e){if(ls(this.mode)&&this.opts.classicMPC!==!0)return Nd(this);let t=performance.now(),n=null,r=1/0,s=this.reselect&&this.moving&&this.opts.index==null?this.choices:[this.p],c=ut(.045*((this.v[0]-this.vx)*pn(this.course)+(this.v[1]-this.vy)*on(this.course)),-.075,.075);for(let l of s)for(let u of e&&!this.crossing&&this.opts.probe!==!1?[0,-.1,.1]:[0]){let h=this.solveFor(l,c+u,this.opts.iterations||24),p=1e4*h.misses+h.score+l.penalty+u*u*.2+(l!==this.p&&this.cycles?.18:0);p<r&&(n=h,r=p)}if(!n)throw Error("No finite force solution");this.plan=n,this.p=n.p,this.next=this.tick+20,this.solved++,this.lastMS=performance.now()-t,this.moving&&(this.reselect=!1)}path(){let e=this.opts,t=this.active.length,n=this.t>=.26&&t>=3,r=Jt(this.heading-this.ang),s=!this.crossing&&this.clearance?.cap===0,c=!s&&ri(r)>.005&&t>=3,l=n?yn(this.cap,this.target)*(c?ut(1-.65*ri(r),.25,1):1):0,u=e.accel??2.12,h=l*pn(this.course)-this.vx,p=l*on(this.course)-this.vy,f=yn(6,u/Nn(1e-4,vs(h,p)));this.ax=Ha(this.ax,h*f,20*_t),this.ay=Ha(this.ay,p*f,20*_t),this.vx+=this.ax*_t,this.vy+=this.ay*_t,this.rotSpeed=n&&!s&&this.crossing?.speed!==0?Ha(this.rotSpeed,ut(1.6*r,-.39,.39),_t*1.35):0,this.ang+=this.rotSpeed*_t,this.X+=this.vx*_t,this.Y+=this.vy*_t,this.moving=n&&(c||l>.01||vs(this.vx,this.vy)>.03),this.crossing&&!this.crossing.speed&&(this.moving=!1);let m=this.q[0],g=this.q[1],x=0;if(this.crossing)for(let b of this.active){let y=this.air[b],v=y?y.from[2]+(y.end[2]-y.from[2])*Th(ut((this.t-y.start)/y.dur,0,1)):this.dest[b][2];x+=(v-Mt)/t}else{x=this.ground(m,g)*.42;for(let b of this.active){let y=vo(...this.pose.body[b],this.ang);x+=.58*this.ground(m+y[0],g+y[1])/t}}this.zvel=Ha(this.zvel,ut((this.hipHeight+x-this.zbase)*8,-.85,.85),_t*6),this.zbase+=this.zvel*_t,this.moving&&(this.phase+=_t/this.p.T,this.phase>=1&&(this.phase--,this.cycles++,this.reselect=!0))}control(){if(this.symmetric&&this.turning&&this.clocking&&ri(Jt(this.actualYaw-this.ang))>.08&&this.tick-(this.rebase||0)>60){this.rebase=this.tick;let A=Jt(this.actualYaw-this.ang),B=pn(A),U=on(A),H=W=>{let Y=W[0]-this.X,q=W[1]-this.Y;W[0]=this.X+B*Y-U*q,W[1]=this.Y+U*Y+B*q};this.ang+=A;for(let W of this.active)H(this.dest[W]),this.air[W]&&(H(this.air[W].from),H(this.air[W].end))}this.path();let e=!1;for(let A of this.active){let B=this.air[A],U=this.p,H=Ah(this.phase-U.phase[A]);(B?this.t>=B.start+B.dur:this.moving&&H>=U.duty&&H<U.duty+_t/U.T)&&(e=!0)}(this.tick>=this.next||e)&&this.optimize(e);let{p:t,phase:n,X:r,Y:s,vx:c,vy:l,ang:u,ref:h,rate:p,active:f,acc:m,v:g,q:x}=this,[b]=this.bounce(t,n),y=this.mode==="bound"&&this.opts.hipHeight===qn?4.55:5,v=this.symmetric&&!this.turning?y:1,T=Jt(Ch(x)-u),w=ut(-1.9*v*T-.14*(g[5]-this.rotSpeed),-Nn(.49,v*.22),Nn(.49,v*.22)),M=-(g[0]-c)*on(this.course)+(g[1]-l)*pn(this.course),R=ut(-.6*M,-1.1,1.1)*(this.mode==="bound"&&this.symmetric&&this.turning?.25:1);this.clip=0,this.guard=!1;for(let A=0;A<f.length;A++){let B=f[A],U=this.dest[B],H=Ah(n-t.phase[B]),W=B*4;if(!this.air[B]&&this.moving&&H>=t.duty&&H<t.duty+_t/t.T+1e-6){let G=t.T*(1-t.duty),j=this.legAnchor(B,G+.5*t.T*t.duty,this.plan.lead),ie=vs(j[0]-U[0],j[1]-U[1]),ge=yn(1,5.8/Nn(.01,ie));ge<1&&(j[0]=U[0]+ge*(j[0]-U[0]),j[1]=U[1]+ge*(j[1]-U[1]));let De=0;for(let rt=1;rt<7;rt++){let le=rt/7;De=Nn(De,this.floor((1-le)*U[0]+le*j[0],(1-le)*U[1]+le*j[1])+Mt-((1-le)*U[2]+le*j[2]))}let $e={start:this.t,dur:G,from:U.slice(),end:j,peak:j.peak,lift:t.lift+yn(.4,De*1.3)},at=!j.unsafe&&!this.crossing&&this.clearance?.flight(this,B,$e);at&&(this.clearance.rejected=at),j.unsafe||at?(this.holdUntil=this.tick+160,this.rejected=(this.rejected||0)+1):this.air[B]=$e}let Y=this.air[B];if(Y){let G=yn(1,(this.t-Y.start)/Y.dur),j=Th(G);if(Y.peak!==void 0)po(Y,G,U);else{for(let ie=0;ie<3;ie++)U[ie]=Y.from[ie]+(Y.end[ie]-Y.from[ie])*j;U[2]+=Y.lift*on(kd*G)**2}G>=1&&(this.air[B]=null)}else U[0]+=_t*(w*(U[1]-s)+R*on(this.course)),U[1]-=_t*(w*(U[0]-r)+R*pn(this.course));let q=vo(U[0]-r,U[1]-s,-u),$=h.slice(W,W+4);Xi(B,...q,U[2]-this.zbase-b,h,W);for(let G=0;G<4;G++){let j=W+G,ie=ys[G][0]+.045,ge=ys[G][1]-.045;(h[j]<ie||h[j]>ge)&&(this.guard=!0,this.guards++),h[j]=ut(h[j],ie,ge);let De=(h[j]-$[G])/_t;m[6+4*A+G]=ut((De-p[j])/_t,-130,130),p[j]=De}}m[0]=this.ax,m[1]=this.ay,f.length&&this.M.mj_mulM(this.m,this.d,this.buf2,m);let C=this.buf2.GetView(),O=this.d.ctrl,F=this.d.qfrc_bias,P=this.plan.forces;for(let A=0;A<f.length;A++){let B=f[A],U=4*B,H=3*B,W=h[U]+un[B]+u,Y=h[U+1],q=Y+h[U+2],$=q+h[U+3],G=pn(W),j=on(W),ie=ti*pn($),ge=ie+Si*pn(q),De=ge+Xn*pn(Y),$e=ti*on($),at=$e+Si*on(q),rt=at+Xn*on(Y),le=G*P[H]+j*P[H+1],ce=G*P[H+1]-j*P[H],be=P[H+2],We=[De*ce,De*be-rt*le,ge*be-at*le,ie*be-$e*le];for(let Ce=0;Ce<4;Ce++){let de=U+Ce,Pe=A*4+Ce,X=F[6+Pe]+(this.opts.ff??.93)*C[6+Pe]+30*p[de]-(this.air[B]?0:this.opts.force??1)*We[Ce]+Zy[Ce]*(this.opts.kp??(this.plan.classic?.55:1))*(h[de]-x[7+de])+Jy[Ce]*(this.opts.kd??(this.plan.classic?.72:1))*(p[de]-g[6+de]),st=g[6+de],He=st<0?x[7+de]-ys[Ce][0]:ys[Ce][1]-x[7+de];if(He<.035+.009*ri(st)&&ri(st)>.25){let je=ut((.035+.009*ri(st)-He)/.032,0,1);X=(1-je)*X-je*Math.sign(st)*Mi[Ce],this.guards++}this.u[de]=O[Pe]=ut(X,-Mi[Ce],Mi[Ce]),ri(this.u[de])>=Mi[Ce]-1e-5&&this.clip++}}}step(){this.control(),this.physics(),this.tick++,this.clip&&this.totalClipped++;for(let e of this.active)for(let t=0;t<4;t++){let n=e*4+t,r=this.q[n+7],s=yn(r-ys[t][0],ys[t][1]-r);this.jmin=yn(this.jmin,s),s<0&&this.breach++;let c=this.u[n]*this.v[n+6]*_t;this.posWork+=Nn(0,c),this.negWork+=Nn(0,-c),this.u2+=_t*(this.u[n]/Mi[t])**2}this.contacts?(this.prevContact&&this.offTicks>10&&!this.fault&&this.flights++,this.offTicks=0,this.prevContact=!0):(this.offTicks++,this.totalOff++)}};var{min:Ii,max:xs,abs:Ky,hypot:Bd,atan2:zd,sin:yo,cos:xo}=Math,Ih=i=>Ky(zd(yo(i),xo(i)));function Qy(i,e){if(!e.assist)return 1/0;let t=hn(i).length,n=e.mode||"run";if(t<3)return 0;if(ls(n)||ur(n))return Ii(uo(n),ur(n)&&t<8?.35:1/0);if(n==="strider")return 1.5;if(t===3)return 2.1;if(e.hipHeight===qn)return t===8||i===189?{run:t===8?4:3.6,stride:t===8?3.2:3.6,trot:3.4,gallop:2.4,bound:2}[n]??2:t===4&&(i&15)===i>>4?{stride:3.2,trot:2.8,run:2.2,gallop:2,bound:1.8}[n]??2:t===4?1.2:t===5?1.75:2.2;let r=(i&15)===i>>4;return t===4&&r?{stride:3.2,trot:2.8,run:2.4,gallop:2.4,bound:2}[n]??2.4:t===4?n==="run"?1.2:2.4:t===5?n==="run"?1.9:2:t===8||i===189||r?{stride:t===8?3.2:3.6,run:4.2,trot:3.4,gallop:t===8?3.2:2.8,bound:2.4}[n]??2.4:n==="bound"?1.5:2.8}function Dh(i,e){return e.assist?{...e,speed:Ii(e.speed??2.4,Qy(i,e))}:e}function ex(i,e){let t=1/0,n=i.active;for(let r=0;r<=8;r++){let s=i.t+r*.045;for(let c of n){let l=i.air[c],u=i.fit[c],h=c*4,p=u[0],f=u[1];if(l){let m=ut((s-l.start)/l.dur,0,1),g=m*m*m*(10+m*(-15+6*m));p=l.from[0]+g*(l.end[0]-l.from[0])+i.q[0]-i.X,f=l.from[1]+g*(l.end[1]-l.from[1])+i.q[1]-i.Y}e[h+2]=r?p-e[h]:0,e[h+3]=r?f-e[h+1]:0,e[h]=p,e[h+1]=f}for(let c=0;c<n.length;c++)for(let l=0;l<c;l++){let u=4*n[c],h=4*n[l],p=e[u]-e[h],f=e[u+1]-e[h+1],m=e[u+2]-e[h+2],g=e[u+3]-e[h+3],x=ut((p*m+f*g)/xs(1e-10,m*m+g*g),0,1);p-=m*x,f-=g*x,t=Ii(t,p*p+f*f)}}return Math.sqrt(t)}function tx(i,e,t){let n=i.p,r=i.pose.body,s=i.course-i.ang,c=xo(s)*n.T*(n.duty*.5+.054),l=yo(s)*n.T*(n.duty*.5+.054),u=Ii(i.opts.speed,i.cap);if(u<1.55||i.active.length<4)return 1/0;let h=.235+.075*Ii(1,Ih(i.course-i.opts.course)/.15);for(let p=Ii(1.6,u);;p=Ii(u,p+.1)){for(let f of i.active)for(let m=0;m<2;m++){let g=m?1:-1,x=r[f][0]+g*c*p,b=r[f][1]+g*l*p;Xi(f,x,b,Mt-(i.hipHeight??bi),t);let y=un[f],v=6*f+3*m,T=Xn*xo(t[1]);e[v]=Wi*xo(y)+T*xo(y+t[0]),e[v+1]=Wi*yo(y)+T*yo(y+t[0]),e[v+2]=Xn*yo(t[1])}for(let f of i.active)for(let m of i.active)if(f<m)for(let g=0;g<2;g++){let x=6*f+3*g,b=6*m+3*(1-g),y=e[x]-e[b],v=e[x+1]-e[b+1],T=e[x+2]-e[b+2];if(y*y+v*v+T*T<h*h)return p-.1}if(p>=u)return 1/0}}var Wa=class{constructor(){this.xy=new Float64Array(32),this.knees=new Float64Array(48),this.ik=new Float64Array(4),this.reach=1/0,this.pads=1/0,this.stress=0,this.observed=0,this.until=this.lossUntil=this.hold=0,this.reason="Ready",this.caution=1/0}redirect(e,t){if(e.active.length<4||Bd(e.vx,e.vy)<.35)return;let n=xs(Ih(t),Ih(zd(e.vy,e.vx)-e.opts.course));if(n<.17)return;let r=n>.65,s=r?.72:xs(.85,2.8-3*n);this.corner=e.t<this.until?Ii(this.corner,s):s,this.until=xs(this.until,e.t+(r?xs(1.3,e.p.T):.65*e.p.T))}drop(e){this.lossUntil=e.t+xs(.9,e.p.T),this.stress=0,this.hold=0}update(e){let t=e.active.length;if(this.observed+=(Bd(e.v[0],e.v[1])-this.observed)*_t/.18,this.stress+=((e.clip?1:0)-this.stress)*_t/.34,(e.tick%40===0||this.pattern!==e.p)&&(this.pattern=e.p,this.reach=tx(e,this.knees,this.ik)),e.tick%10===0&&(this.pads=ex(e,this.xy),t>=4&&!ur(e.mode))){let s=e.tilt,c=e.jointMargin;if(s>.13||c<.035||this.pads<.38||this.stress>.48){let l=s>.21||c<.017||this.pads<.22;this.caution=Ii(this.hold>e.t?this.caution:1/0,l?.35:1.35),this.hold=e.t+.42,this.warning=this.pads<.38?"Foot gap":c<.035?"Joint":s>.13?"Tilt":"Torque"}}let n=Ii(e.target,e.cap,e.opts.speed);this.reason=n?n<e.opts.speed-.01?"Route":n<e.requested-.01?"Gait":"Cruise":"Brake";let r=(s,c)=>{s<n&&(n=s,this.reason=c)};return r(this.reach,"Knees"),e.loose&&t>=5&&r(2.35,"Support"),e.loose&&t>=4&&e.t<this.lossUntil+2.1&&e.clearance?.fallen?.length&&r(t===4?1.1:1.65,"Debris"),t===3&&!e.symmetric&&r(1.65,"Support"),t>=4&&e.pose.margin<.45&&r(.7,"Support"),e.t<this.until&&r(this.corner,"Turn"),e.t<this.lossUntil&&r(t>=5?1.45:t===4?.9:.28,"Catch"),e.t<this.hold&&r(this.caution,this.warning),n}};var Xa=class extends Ga{control(){if(super.control(),!(!this.loose||this.active.length!==4||this.opts.brakeGuard===!1)){this.clip=0;for(let e=0;e<this.active.length;e++)for(let t=0;t<4;t++){let n=4*this.active[e]+t,r=this.q[7+n],s=this.v[6+n],c=s<0?r-ho[t][0]:ho[t][1]-r,l=1.5*(s*s*.5/[34,30,32,33][t]+Math.abs(s)*.004)+.025;if(c<l&&Math.abs(s)>.08){let u=ut((l-c)/.055,0,1);this.u[n]=this.d.ctrl[4*e+t]=(1-u)*this.u[n]-u*Math.sign(s)*Mi[t],this.guards++}Math.abs(this.u[n])>=Mi[t]-1e-5&&this.clip++}}}legAnchor(e,t,n=0){let r=super.legAnchor(e,t,n),s=this.p;if(r.unsafe||!this.loose||!this.opts.assist||!this.opts.recover||this.mode!=="run"||this.active.length<5||!this.clearance?.loose?.length||this.crossing)return r;let c=s.T*(1-s.duty);if(Math.abs(t-(c+.5*s.T*s.duty))>1e-6)return r;let l=h=>this.clearance.flight(this,e,{start:this.t,dur:c,from:this.dest[e].slice(),end:h,lift:s.lift}),u=l(r);if(!u||u.box.id>=0)return r;for(let h of[-.24,.24,-.44,.44,-.62,.62]){let p=super.legAnchor(e,t,n+h);if(!p.unsafe&&!l(p))return p}return r}command(e={}){let t=this.p;this.capture=null;let n=this.loose&&this.tick>this.afterDrop&&this.moving&&this.mode==="run"&&this.active.length>=5;super.command(e),n&&this.mode==="run"&&this.opts.recover&&this.opts.assist&&this.opts.catchStep!==!1?this.transfer(t):this.exchange?.start!==this.tick&&(this.exchange=null)}transfer(e){this.phase=(1+this.phase+this.p.duty-e.duty)%1,this.p={...this.p,phase:e.phase};let t=this.active.filter(r=>e.phase[r]===0).length;if(Math.min(t,this.active.length-t)<2)return;let n=[this.p];for(let r of this.choices)n.some(s=>s.duty===r.duty&&s.T===r.T)||n.push({...r,phase:e.phase});this.choices=n}release(e){let t=this.mask,n=this.exchange?.start===this.tick?this.exchange.prior:this.p;if(super.release(e),t===this.mask||!this.opts.recover||this.opts.catchStep===!1||(this.exchange=null,this.opts.assist&&this.moving&&this.active.length>=5&&n.phase.every(s=>s===0||s===.5)&&(this.exchange={start:this.tick,prior:n}),this.active.length!==4||this.mode!=="trot")||this.mask>>4===(this.mask&15))return;let r=s=>this.active.reduce((c,l)=>{let u=this.air[l],h=u&&u.start+u.dur-this.t>.16,p=this.dest[l],f=p[0]-this.X,m=p[1]-this.Y,g=this.pose.body[l],x=Math.cos(this.ang),b=Math.sin(this.ang),y=(x*g[0]-b*g[1]-f)*this.vx+(b*g[0]+x*g[1]-m)*this.vy+(h?2:0);return c+(s.phase[l]===0?y:0)},0);this.capture={start:this.tick,heading:this.heading,choices:this.choices},this.choices=[...this.choices].sort((s,c)=>r(c)-r(s)).slice(0,1),this.p=this.choices[0],this.phase=.28,this.heading=this.ang;for(let s of this.active){let c=this.air[s],l=this.dest[s];if(!c||c.start+c.dur-this.t<.09)continue;let u=this.floor(l[0],l[1])+Mt,h=Math.max(.14,Math.sqrt(Math.max(0,l[2]-u))*.33),p=l[0]+.18*this.vx,f=l[1]+.18*this.vy,m=[p,f,this.floor(p,f)+Mt];if(this.survey){let x=this.q[0]-this.X,b=this.q[1]-this.Y,[y,v,T,w]=this.survey.foot(p+x,f+b);if(w===!1)continue;m=[y-x,v-b,T+Mt]}let g={start:this.t,dur:h,lift:0,from:l.slice(),end:m};this.clearance?.flight(this,s,g)||(this.air[s]=g)}}path(){let e=this.exchange;e&&this.tick===e.start&&(this.mode==="run"||this.mode==="stride"?this.transfer(e.prior):this.exchange=null);let t=this.capture;if(t){let n=(this.tick-t.start)*_t;n>.7&&(this.choices=t.choices),n>=1.5&&(this.heading=t.heading,this.capture=null)}super.path(),this.exchange&&((this.tick-e.start)*_t<this.p.T?this.reselect=!1:this.exchange=null)}};var{sin:Vd,cos:Hd,abs:So,min:Di,hypot:qa,PI:Gd}=Math;function Ss(i){return hn(i).length!==3?null:un.find((e,t)=>i>>t&1&&i>>(t+3)%8&1&&i>>(t+5)%8&1)??null}function Wd(i,e){if(!e.assist||e.auto===!1||!["bound","strider"].includes(e.mode))return null;let t=Ss(i);return t===null?null:Jt((e.course??0)-t)}function nx(i,e){return e.assist&&e.speed>2.4&&hn(i).length===4&&zr(i,e).minJoint<.12}var Xd=class extends Xa{constructor(e,t={}){let n=t.mask??255,r=t.speed??2.4;t=Dh(n,t);let s=Wd(n,t),c=nx(n,t);super(e,s!==null?{...t,yaw:s,auto:!1}:c?{...t,speed:2.4}:t),s!==null&&(this.opts.auto=!0,this.opts.yaw=t.yaw??0),this.requested=r,this.governor=new Wa,this.stage="Ready",this.limitSpeed=Di(this.cap,this.target),this.aimYaw=this.heading,this.ramp=this.limitSpeed,this.changeTick=-1e4,this.aligned=this.driftTime=0,this.tripod(s)}tripod(e){if(this.symmetric=e!==null||!!(this.opts.assist&&this.opts.auto===!1&&(this.mode==="strider"||this.mode==="bound")&&Ss(this.mask)!==null),this.clocking=!1,this.mode==="strider"){this.primary=this.p,this.cap=Di(this.cap,1.5);return}if(this.primary=null,!this.symmetric)return;let t=this.opts.hipHeight===qn;this.p={...this.p,T:.48,duty:t?.49:.56,mid:t?.245:.28,freq:1,amp:.08,lift:t?.12:.14,name:"Axial bound",phase:Array(8).fill(0)},this.choices=[this.p],this.primary=this.p}command(e={}){if((e.mode!==void 0||e.speed===0)&&(this.pendingSlew=null),e.speed===0&&e.mode===void 0&&(this.capture||this.exchange||this.boundUntil!=null||this.braced)){this.requested=this.target=this.opts.speed=0;return}let t=this.aimYaw,n=this.mode,r=this.opts.course;(e.mode!==void 0||e.course!==void 0||e.speed!==void 0)&&(this.braced=!1,this.boundUntil=null),this.requested=e.speed??this.requested;let s=Dh(this.mask,{...this.opts,...e,speed:this.requested});super.command({...e,speed:s.speed});let c=Wd(this.mask,this.opts);if(this.opts.assist&&this.active.length===4&&this.pose.minJoint<.12&&this.target>2.4?(this.target=this.opts.speed=2.4,this.pose=zr(this.mask,{...this.opts,speed:2.4,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()):c!==null&&(this.pose=zr(this.mask,{...this.opts,auto:!1,yaw:c}),this.setup()),this.tripod(c),this.aimYaw=this.heading,!this.opts.assist)return;if(e.course!==void 0&&this.governor.redirect(this,this.opts.course-r),this.mode==="strider"&&this.symmetric&&e.speed===0){this.turning=!1;return}(this.tick>0&&n==="bound"&&this.mode==="strider"&&this.symmetric||So(Jt(t-this.heading))>.1||So(Jt(this.actualYaw-this.heading))>.14)&&this.startTurn()}slew(e){if(this.braced)return;if(!this.opts.assist||this.active.length<3)return this.command(e);if(this.capture||this.boundUntil!=null||this.exchange){this.pendingSlew={...this.pendingSlew,...e};return}let{p:t,phase:n,clocking:r,primary:s,symmetric:c,turning:l,changeTick:u}=this,h=e.course!==void 0||e.yaw!==void 0;if(this.command(e),e.hipHeight!=null&&(this.mode==="run"||this.mode==="gallop")&&this.active.length>=6)this.p={...t,lift:this.p.lift,amp:this.p.amp};else if(e.hipHeight!=null&&c&&!r&&this.mode==="bound"){this.reselect=!1;return}else this.p=t;this.phase=n,this.reselect=!1,this.active.length>3?(this.slewUntil=this.tick+Math.round(Math.max(1.3,t.T)/_t),h&&(this.steerUntil=this.slewUntil)):(c||!this.opts.auto&&Ss(this.mask)!==null)&&(this.symmetric=!0,this.primary=e.hipHeight!=null?this.primary:s??t,this.clocking=r,this.choices=[t],l&&this.turning&&(this.changeTick=u))}startTurn(){this.changeTick=this.tick,this.aligned=this.driftTime=0,this.turning=!0}release(e){let t=this.mask,n=this.active.length;(t&e)!==t&&(this.pendingSlew=this.steerUntil=this.slewUntil=null);let r=this.active.find(l=>!(e>>l&1)),s=!!this.air[r],c=n===6&&this.mode==="stride"&&this.pose.travel[r]?.[0]>1.6&&qa(this.vx,this.vy)>2.4;super.release(e),!(t===this.mask||!this.opts.assist)&&(this.active.length>=5&&this.opts.recover&&["stride","gallop"].includes(this.mode)&&this.command({mode:"run"}),this.governor.drop(this),this.startTurn(),this.opts.recover&&(c&&this.active.length===5&&(this.command({mode:"bound"}),this.phase=s?.15:.175,this.boundUntil=this.tick+Math.round((2-this.phase)*this.p.T/_t)),n===4&&this.active.length===3&&Ss(this.mask)===null&&this.brace()))}brace(){this.braced=!0,this.pose=zr(this.mask,{...this.opts,auto:!1,yaw:this.ang,speed:1.65}),this.setup(),this.aimYaw=this.heading;let e=Hd(this.ang),t=Vd(this.ang);for(let n of this.active){let r=this.air[n];if(!r||r.peak!==void 0)continue;let s=r.start+r.dur-this.t;if(s<.18)continue;let c=this.pose.body[n],l=r.end,u=(l[0]+this.X+e*c[0]-t*c[1]+this.vx*(s+.18))*.5,h=(l[1]+this.Y+t*c[0]+e*c[1]+this.vy*(s+.18))*.5;if(qa(u-l[0],h-l[1])>3*s)continue;let p=this.q[0]-this.X,f=this.q[1]-this.Y,[m,g,x,b]=this.survey?.foot(u+p,h+f)??[u+p,h+f,this.floor(u,h)];if(b===!1)continue;let y=[m-p,g-f,x+Mt],v=(this.t-r.start)/r.dur,T=v*v*v*(10+v*(-15+6*v)),w=r.from.map((R,C)=>R-(y[C]-l[C])*T/(1-T)),M={...r,from:w,end:y};this.clearance?.flight(this,n,M)||(this.air[n]=M)}}bounce(e,t){if(!this.symmetric||e!==this.primary||!this.moving)return super.bounce(e,t);let n=2*Gd*(t-e.mid);return[-e.amp*Hd(n),e.amp*2*Gd/e.T*Vd(n)]}switchClock(e){this.choices=[this.p=e],this.phase=0,this.next=0}pivot(){let e=Array(8).fill(0),t=this.active.indexOf(un.indexOf(Ss(this.mask))),n=this.opts.auto&&this.mode==="bound"&&this.opts.hipHeight===qn,r=Jt(this.aimYaw-this.actualYaw)>0!==n?1:2;this.active.forEach((s,c)=>e[s]=(c+3-t)*r%3/3),this.switchClock({...this.primary,T:.48,duty:n?.5:.67,amp:0,lift:n?.07:.075,phase:e,name:"Pivot steps"}),this.clocking=!0}optimize(e){super.optimize(this.mode==="strider"?!1:e)}control(){let e=this.target,t=this.course;if(this.boundUntil!=null&&this.tick>=this.boundUntil){let s=this.pendingSlew;this.exchange=null,this.command({mode:"run"}),this.phase=0,this.pendingSlew=s,this.course=t,this.target=e}if(this.pendingSlew&&!this.capture&&this.boundUntil==null&&!this.exchange){let s=this.pendingSlew;this.pendingSlew=null,this.slew(s),this.target=e,this.course=t}this.pendingSlew?.speed!=null&&(this.target=Di(this.target,this.pendingSlew.speed)),this.braced&&(this.target=0),this.tick<this.steerUntil&&(this.target=Di(this.target,.72)),!this.opts.auto&&(this.active.length===4||this.active.length===6)&&(this.target=Di(this.target,2.4));let n=this.symmetric&&!this.opts.auto,r=this.symmetric&&this.opts.auto&&this.mode==="strider"&&!this.turning;if(n&&(this.target=Di(this.target,.85)),n&&!this.clocking&&qa(this.vx,this.vy)<.65&&(this.target>.01||So(Jt(this.aimYaw-this.ang))>.005)&&this.pivot(),r&&e<=.01)this.heading=this.ang;else if(r){let s=ut(Jt(t-this.opts.course),-.95,.95);this.heading=this.ang+ut(Jt(this.aimYaw+s-.14-this.ang),-.18/1.6,.18/1.6),this.course=this.ang+Ss(this.mask)}this.symmetric&&this.turning&&(this.target=Di(this.target,this.mode==="strider"?.2:.28)),super.control(),this.target=e,this.course=t}path(){if(!this.opts.assist||this.active.length<3){this.stage=this.active.length<3?"Brake":"Trial",this.limitSpeed=Di(this.cap,this.target),super.path();return}let e=this.symmetric&&this.mode==="strider"&&!this.turning?this.heading:this.aimYaw,t=this.active.length,n=So(Jt(e-this.actualYaw)),r=qa(this.vx,this.vy),s=this.cap;if(this.symmetric&&!this.turning&&(this.mode!=="strider"||this.target>.01)){this.driftTime=n>.15?this.driftTime+_t:0;let f=this.mode==="strider"&&this.opts.compact&&this.opts.speed>.75*this.cap;this.driftTime>(f?.4:.32)&&this.startTurn()}let c=(this.tick-this.changeTick)*_t,l=this.capture?1.5:t===3?.4:.18,u=this.governor,h=u.update(this),p=this.symmetric?.036:.1;if(this.turning){let f=n<p&&this.tilt<.13&&this.jointMargin>.025&&!this.capture&&c>l;this.aligned=f?this.aligned+_t:0,this.symmetric&&r<.6&&!this.clocking&&c>l&&n>p&&this.pivot(),this.aligned>.18&&(!this.clocking||this.mode!=="strider"||this.opts.compact||this.contacts===this.mask&&this.air.every(m=>!m||m.start+m.dur-this.t<.026))&&(this.clocking&&this.opts.auto&&(this.switchClock(this.primary),this.clocking=!1),this.turning=!1)}if(this.turning?(this.ramp=Di(h,t===3?this.mode==="strider"?.2:.28:t===4?.9:1.45),this.stage=c<l?"Catch":"Align"):(this.ramp=Di(h,this.ramp+_t*1.6),this.stage=h<.01?"Brake":this.ramp+.05<h||r+.15<h?"Accelerate":"Cruise"),this.braced?(u.reason="Brace",this.stage="Brace"):this.turning&&this.ramp<=h&&h>0?u.reason=this.stage:this.ramp+.05<h&&(u.reason="Ramp"),this.tick<this.steerUntil&&this.ramp===.72&&(u.reason="Turn"),this.limitSpeed=this.ramp,this.symmetric||(this.target=this.ramp),this.cap=this.ramp,this.turning&&!this.capture){let f=this.symmetric?.2:t===4?ut(this.pose.minJoint+.078,.14,.36):.23;this.heading=this.ang+ut(Jt(this.aimYaw-this.ang),-f/1.6,f/1.6),!this.symmetric&&r>1.55&&(this.heading=this.ang),this.symmetric&&(r>.65||So(Jt(this.ang-this.actualYaw))>.23&&n>p)&&(this.heading=this.ang)}super.path(),this.tick<this.slewUntil&&(this.reselect=!1),!this.capture&&this.turning&&(this.heading=this.aimYaw),this.cap=s}};var ix=(async function(i={}){var e,t=i,n=typeof window=="object",r=typeof WorkerGlobalScope<"u",s=typeof process=="object"&&process.versions?.node&&process.type!="renderer",c=!n&&!s&&!r;if(s){let{createRequire:o}=await import("module");var l=o(import.meta.url)}var u=[],h="./this.program",p=(o,a)=>{throw a},f=import.meta.url,m="";function g(o){return t.locateFile?t.locateFile(o,m):m+o}var x,b;if(s){if(!(typeof process=="object"&&process.versions?.node&&process.type!="renderer"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");var y=process.versions.node,v=y.split(".").slice(0,3);if(v=v[0]*1e4+v[1]*100+v[2].split("-")[0]*1,v<16e4)throw new Error("This emscripten-generated code requires node v16.0.0 (detected v"+y+")");var T=l("fs");f.startsWith("file:")&&(m=l("path").dirname(l("url").fileURLToPath(f))+"/"),b=a=>{a=P(a)?new URL(a):a;var d=T.readFileSync(a);return F(Buffer.isBuffer(d)),d},x=async(a,d=!0)=>{a=P(a)?new URL(a):a;var _=T.readFileSync(a,d?void 0:"utf8");return F(d?Buffer.isBuffer(_):typeof _=="string"),_},process.argv.length>1&&(h=process.argv[1].replace(/\\/g,"/")),u=process.argv.slice(2),p=(a,d)=>{throw process.exitCode=a,d}}else if(c){if(typeof process=="object"&&process.versions?.node&&process.type!="renderer"||typeof window=="object"||typeof WorkerGlobalScope<"u")throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)")}else if(n||r){try{m=new URL(".",f).href}catch{}if(!(typeof window=="object"||typeof WorkerGlobalScope<"u"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");r&&(b=o=>{var a=new XMLHttpRequest;return a.open("GET",o,!1),a.responseType="arraybuffer",a.send(null),new Uint8Array(a.response)}),x=async o=>{if(P(o))return new Promise((d,_)=>{var S=new XMLHttpRequest;S.open("GET",o,!0),S.responseType="arraybuffer",S.onload=()=>{if(S.status==200||S.status==0&&S.response){d(S.response);return}_(S.status)},S.onerror=_,S.send(null)});var a=await fetch(o,{credentials:"same-origin"});if(a.ok)return a.arrayBuffer();throw new Error(a.status+" : "+a.url)}}else throw new Error("environment detection error");var w=console.log.bind(console),M=console.error.bind(console);F(!c,"shell environment detected but not enabled at build time.  Add `shell` to `-sENVIRONMENT` to enable.");var R;typeof WebAssembly!="object"&&M("no native wasm support detected");var C=!1,O;function F(o,a){o||oe("Assertion failed"+(a?": "+a:""))}var P=o=>o.startsWith("file://");function A(){var o=ah();F((o&3)==0),o==0&&(o+=4),Pe[o>>2]=34821223,Pe[o+4>>2]=2310721022,Pe[0]=1668509029}function B(){if(!C){var o=ah();o==0&&(o+=4);var a=Pe[o>>2],d=Pe[o+4>>2];(a!=34821223||d!=2310721022)&&oe(`Stack overflow! Stack cookie has been overwritten at ${ze(o)}, expected hex dwords 0x89BACDFE and 0x2135467, but received ${ze(d)} ${ze(a)}`),Pe[0]!=1668509029&&oe("Runtime error: The application has corrupted its heap memory area (address zero)!")}}class U extends Error{}class H extends U{}class W extends U{constructor(a){super(a),this.excPtr=a;let d=Xf(a);this.name=d[0],this.message=d[1]}}var Y=!0;(()=>{var o=new Int16Array(1),a=new Int8Array(o.buffer);if(o[0]=25459,a[0]!==115||a[1]!==99)throw"Runtime error: expected the system to be little-endian! (Run with -sSUPPORT_BIG_ENDIAN to bypass)"})();function q(o){Object.getOwnPropertyDescriptor(t,o)||Object.defineProperty(t,o,{configurable:!0,set(){oe(`Attempt to set \`Module.${o}\` after it has already been processed.  This can happen, for example, when code is injected via '--post-js' rather than '--pre-js'`)}})}function $(o){return()=>F(!1,`call to '${o}' via reference taken before Wasm module initialization`)}function G(o){Object.getOwnPropertyDescriptor(t,o)&&oe(`\`Module.${o}\` was supplied but \`${o}\` not included in INCOMING_MODULE_JS_API`)}function j(o){return o==="FS_createPath"||o==="FS_createDataFile"||o==="FS_createPreloadedFile"||o==="FS_unlink"||o==="addRunDependency"||o==="FS_createLazyFile"||o==="FS_createDevice"||o==="removeRunDependency"}function ie(o,a){typeof globalThis<"u"&&!Object.getOwnPropertyDescriptor(globalThis,o)&&Object.defineProperty(globalThis,o,{configurable:!0,get(){a()}})}function ge(o,a){ie(o,()=>{mt(`\`${o}\` is not longer defined by emscripten. ${a}`)})}ge("buffer","Please use HEAP8.buffer or wasmMemory.buffer"),ge("asm","Please use wasmExports instead");function De(o){ie(o,()=>{var a=`\`${o}\` is a library symbol and not included by default; add it to your library.js __deps or to DEFAULT_LIBRARY_FUNCS_TO_INCLUDE on the command line`,d=o;d.startsWith("_")||(d="$"+o),a+=` (e.g. -sDEFAULT_LIBRARY_FUNCS_TO_INCLUDE='${d}')`,j(o)&&(a+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),mt(a)}),$e(o)}function $e(o){Object.getOwnPropertyDescriptor(t,o)||Object.defineProperty(t,o,{configurable:!0,get(){var a=`'${o}' was not exported. add it to EXPORTED_RUNTIME_METHODS (see the Emscripten FAQ)`;j(o)&&(a+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),oe(a)}})}var at,rt,le,ce,be,We,Ce,de,Pe,X,st,He,je,Be=!1;function Ct(){var o=le.buffer;ce=new Int8Array(o),We=new Int16Array(o),be=new Uint8Array(o),Ce=new Uint16Array(o),de=new Int32Array(o),Pe=new Uint32Array(o),X=new Float32Array(o),st=new Float64Array(o),He=new BigInt64Array(o),je=new BigUint64Array(o)}F(typeof Int32Array<"u"&&typeof Float64Array<"u"&&Int32Array.prototype.subarray!=null&&Int32Array.prototype.set!=null,"JS engine does not provide full typed array support");function ke(){if(t.preRun)for(typeof t.preRun=="function"&&(t.preRun=[t.preRun]);t.preRun.length;)Me(t.preRun.shift());q("preRun"),Z(Ve)}function ht(){F(!Be),Be=!0,B(),!t.noFSInit&&!I.initialized&&I.init(),ot.init(),Or.__wasm_call_ctors(),I.ignorePermissions=!1}function Vt(){if(B(),t.postRun)for(typeof t.postRun=="function"&&(t.postRun=[t.postRun]);t.postRun.length;)Re(t.postRun.shift());q("postRun"),Z(Ee)}var Rt=0,V=null,N={},re=null;function me(o){Rt++,t.monitorRunDependencies?.(Rt),o?(F(!N[o]),N[o]=1,re===null&&typeof setInterval<"u"&&(re=setInterval(()=>{if(C){clearInterval(re),re=null;return}var a=!1;for(var d in N)a||(a=!0,M("still waiting on run dependencies:")),M(`dependency: ${d}`);a&&M("(end of list)")},1e4))):M("warning: run dependency added without ID")}function ye(o){if(Rt--,t.monitorRunDependencies?.(Rt),o?(F(N[o]),delete N[o]):M("warning: run dependency removed without ID"),Rt==0&&(re!==null&&(clearInterval(re),re=null),V)){var a=V;V=null,a()}}function oe(o){t.onAbort?.(o),o="Aborted("+o+")",M(o),C=!0;var a=new WebAssembly.RuntimeError(o);throw rt?.(a),a}function Oe(o,a){return(...d)=>{F(Be,`native function \`${o}\` called before runtime initialization`);var _=Or[o];return F(_,`exported native function \`${o}\` not found`),F(d.length<=a,`native function \`${o}\` called with ${d.length} args but expects ${a}`),_(...d)}}var Ae;function qe(){return t.locateFile?g("mujoco.wasm"):new URL("mujoco.wasm",import.meta.url).href}function Ye(o){if(o==Ae&&R)return new Uint8Array(R);if(b)return b(o);throw"both async and sync fetching of the wasm failed"}async function Te(o){if(!R)try{var a=await x(o);return new Uint8Array(a)}catch{}return Ye(o)}async function Ue(o,a){try{var d=await Te(o),_=await WebAssembly.instantiate(d,a);return _}catch(S){M(`failed to asynchronously prepare wasm: ${S}`),P(Ae)&&M(`warning: Loading from a file URI (${Ae}) is not supported in most browsers. See https://emscripten.org/docs/getting_started/FAQ.html#how-do-i-run-a-local-webserver-for-testing-why-does-my-program-stall-in-downloading-or-preparing`),oe(S)}}async function it(o,a,d){if(!o&&typeof WebAssembly.instantiateStreaming=="function"&&!P(a)&&!s)try{var _=fetch(a,{credentials:"same-origin"}),S=await WebAssembly.instantiateStreaming(_,d);return S}catch(E){M(`wasm streaming compile failed: ${E}`),M("falling back to ArrayBuffer instantiation")}return Ue(a,d)}function Ze(){return{env:id,wasi_snapshot_preview1:id}}async function Fe(){function o(D,L){return Or=D.exports,le=Or.memory,F(le,"memory not found in wasm exports"),Ct(),wa=Or.__indirect_function_table,F(wa,"table not found in wasm exports"),S_(Or),ye("wasm-instantiate"),Or}me("wasm-instantiate");var a=t;function d(D){return F(t===a,"the Module object should not be replaced during async compilation - perhaps the order of HTML elements is wrong?"),a=null,o(D.instance)}var _=Ze();if(t.instantiateWasm)return new Promise((D,L)=>{try{t.instantiateWasm(_,(z,J)=>{D(o(z,J))})}catch(z){M(`Module.instantiateWasm callback failed with error: ${z}`),L(z)}});Ae??=qe();var S=await it(R,Ae,_),E=d(S);return E}class ct{name="ExitStatus";constructor(a){this.message=`Program terminated with exit(${a})`,this.status=a}}var Z=o=>{for(;o.length>0;)o.shift()(t)},Ee=[],Re=o=>Ee.push(o),Ve=[],Me=o=>Ve.push(o),_e=!0,ze=o=>(F(typeof o=="number"),o>>>=0,"0x"+o.toString(16).padStart(8,"0")),se=o=>jf(o),ue=()=>Qf(),mt=o=>{mt.shown||={},mt.shown[o]||(mt.shown[o]=1,s&&(o="warning: "+o),M(o))},Vn=typeof TextDecoder<"u"?new TextDecoder:void 0,Qt=(o,a=0,d=NaN)=>{for(var _=a+d,S=a;o[S]&&!(S>=_);)++S;if(S-a>16&&o.buffer&&Vn)return Vn.decode(o.subarray(a,S));for(var E="";a<S;){var D=o[a++];if(!(D&128)){E+=String.fromCharCode(D);continue}var L=o[a++]&63;if((D&224)==192){E+=String.fromCharCode((D&31)<<6|L);continue}var z=o[a++]&63;if((D&240)==224?D=(D&15)<<12|L<<6|z:((D&248)!=240&&mt("Invalid UTF-8 leading byte "+ze(D)+" encountered when deserializing a UTF-8 string in wasm memory to a JS string!"),D=(D&7)<<18|L<<12|z<<6|o[a++]&63),D<65536)E+=String.fromCharCode(D);else{var J=D-65536;E+=String.fromCharCode(55296|J>>10,56320|J&1023)}}return E},Hn=(o,a)=>(F(typeof o=="number",`UTF8ToString expects a number (got ${typeof o})`),o?Qt(be,o,a):""),Vi=(o,a,d,_)=>oe(`Assertion failed: ${Hn(o)}, at: `+[a?Hn(a):"unknown filename",d,_?Hn(_):"unknown function"]),In=[],Rr=0,da=o=>{var a=new Pr(o);return a.get_caught()||(a.set_caught(!0),Rr--),a.set_rethrown(!1),In.push(a),Pa(o),nd(o)},os=()=>{if(!In.length)return 0;var o=In[In.length-1];return Pa(o.excPtr),o.excPtr},Gn=0,as=()=>{xe(0,0),F(In.length>0);var o=In.pop();ch(o.excPtr),Gn=0};class Pr{constructor(a){this.excPtr=a,this.ptr=a-24}set_type(a){Pe[this.ptr+4>>2]=a}get_type(){return Pe[this.ptr+4>>2]}set_destructor(a){Pe[this.ptr+8>>2]=a}get_destructor(){return Pe[this.ptr+8>>2]}set_caught(a){a=a?1:0,ce[this.ptr+12]=a}get_caught(){return ce[this.ptr+12]!=0}set_rethrown(a){a=a?1:0,ce[this.ptr+13]=a}get_rethrown(){return ce[this.ptr+13]!=0}init(a,d){this.set_adjusted_ptr(0),this.set_type(a),this.set_destructor(d)}set_adjusted_ptr(a){Pe[this.ptr+16>>2]=a}get_adjusted_ptr(){return Pe[this.ptr+16>>2]}}var Ir=o=>Zf(o),no=o=>{var a=Gn?.excPtr;if(!a)return Ir(0),0;var d=new Pr(a);d.set_adjusted_ptr(a);var _=d.get_type();if(!_)return Ir(0),a;for(var S of o){if(S===0||S===_)break;var E=d.ptr+16;if(td(S,_,E))return Ir(S),a}return Ir(_),a},Xl=()=>no([]),ql=o=>no([o]),$l=(o,a)=>no([o,a]),pa=()=>{var o=In.pop();o||oe("no exception to throw");var a=o.excPtr;throw o.get_rethrown()||(In.push(o),o.set_rethrown(!0),o.set_caught(!1),Rr++),Gn=new W(a),Gn},Yl=o=>{if(o){var a=new Pr(o);In.push(a),a.set_rethrown(!0),pa()}},k=(o,a,d)=>{var _=new Pr(o);throw _.init(a,d),Gn=new W(o),Rr++,Gn},Q=()=>Rr,ae=o=>{throw Gn||(Gn=new W(o)),Gn},te={isAbs:o=>o.charAt(0)==="/",splitPath:o=>{var a=/^(\/?|)([\s\S]*?)((?:\.{1,2}|[^\/]+?|)(\.[^.\/]*|))(?:[\/]*)$/;return a.exec(o).slice(1)},normalizeArray:(o,a)=>{for(var d=0,_=o.length-1;_>=0;_--){var S=o[_];S==="."?o.splice(_,1):S===".."?(o.splice(_,1),d++):d&&(o.splice(_,1),d--)}if(a)for(;d;d--)o.unshift("..");return o},normalize:o=>{var a=te.isAbs(o),d=o.slice(-1)==="/";return o=te.normalizeArray(o.split("/").filter(_=>!!_),!a).join("/"),!o&&!a&&(o="."),o&&d&&(o+="/"),(a?"/":"")+o},dirname:o=>{var a=te.splitPath(o),d=a[0],_=a[1];return!d&&!_?".":(_&&(_=_.slice(0,-1)),d+_)},basename:o=>o&&o.match(/([^\/]+|\/)\/*$/)[1],join:(...o)=>te.normalize(o.join("/")),join2:(o,a)=>te.normalize(o+"/"+a)},ee=()=>{if(s){var o=l("crypto");return a=>o.randomFillSync(a)}return a=>crypto.getRandomValues(a)},we=o=>{(we=ee())(o)},Ie={resolve:(...o)=>{for(var a="",d=!1,_=o.length-1;_>=-1&&!d;_--){var S=_>=0?o[_]:I.cwd();if(typeof S!="string")throw new TypeError("Arguments to path.resolve must be strings");if(!S)return"";a=S+"/"+a,d=te.isAbs(S)}return a=te.normalizeArray(a.split("/").filter(E=>!!E),!d).join("/"),(d?"/":"")+a||"."},relative:(o,a)=>{o=Ie.resolve(o).slice(1),a=Ie.resolve(a).slice(1);function d(J){for(var ne=0;ne<J.length&&J[ne]==="";ne++);for(var he=J.length-1;he>=0&&J[he]==="";he--);return ne>he?[]:J.slice(ne,he-ne+1)}for(var _=d(o.split("/")),S=d(a.split("/")),E=Math.min(_.length,S.length),D=E,L=0;L<E;L++)if(_[L]!==S[L]){D=L;break}for(var z=[],L=D;L<_.length;L++)z.push("..");return z=z.concat(S.slice(D)),z.join("/")}},Ge=[],Ne=o=>{for(var a=0,d=0;d<o.length;++d){var _=o.charCodeAt(d);_<=127?a++:_<=2047?a+=2:_>=55296&&_<=57343?(a+=4,++d):a+=3}return a},tt=(o,a,d,_)=>{if(F(typeof o=="string",`stringToUTF8Array expects a string (got ${typeof o})`),!(_>0))return 0;for(var S=d,E=d+_-1,D=0;D<o.length;++D){var L=o.codePointAt(D);if(L<=127){if(d>=E)break;a[d++]=L}else if(L<=2047){if(d+1>=E)break;a[d++]=192|L>>6,a[d++]=128|L&63}else if(L<=65535){if(d+2>=E)break;a[d++]=224|L>>12,a[d++]=128|L>>6&63,a[d++]=128|L&63}else{if(d+3>=E)break;L>1114111&&mt("Invalid Unicode code point "+ze(L)+" encountered when serializing a JS string to a UTF-8 string in wasm memory! (Valid unicode code points should be in range 0-0x10FFFF)."),a[d++]=240|L>>18,a[d++]=128|L>>12&63,a[d++]=128|L>>6&63,a[d++]=128|L&63,D++}}return a[d]=0,d-S},nt=(o,a,d)=>{var _=d>0?d:Ne(o)+1,S=new Array(_),E=tt(o,S,0,S.length);return a&&(S.length=E),S},Ke=()=>{if(!Ge.length){var o=null;if(s){var a=256,d=Buffer.alloc(a),_=0,S=process.stdin.fd;try{_=T.readSync(S,d,0,a)}catch(E){if(E.toString().includes("EOF"))_=0;else throw E}_>0&&(o=d.slice(0,_).toString("utf-8"))}else typeof window<"u"&&typeof window.prompt=="function"&&(o=window.prompt("Input: "),o!==null&&(o+=`
`));if(!o)return null;Ge=nt(o,!0)}return Ge.shift()},ot={ttys:[],init(){},shutdown(){},register(o,a){ot.ttys[o]={input:[],output:[],ops:a},I.registerDevice(o,ot.stream_ops)},stream_ops:{open(o){var a=ot.ttys[o.node.rdev];if(!a)throw new I.ErrnoError(43);o.tty=a,o.seekable=!1},close(o){o.tty.ops.fsync(o.tty)},fsync(o){o.tty.ops.fsync(o.tty)},read(o,a,d,_,S){if(!o.tty||!o.tty.ops.get_char)throw new I.ErrnoError(60);for(var E=0,D=0;D<_;D++){var L;try{L=o.tty.ops.get_char(o.tty)}catch{throw new I.ErrnoError(29)}if(L===void 0&&E===0)throw new I.ErrnoError(6);if(L==null)break;E++,a[d+D]=L}return E&&(o.node.atime=Date.now()),E},write(o,a,d,_,S){if(!o.tty||!o.tty.ops.put_char)throw new I.ErrnoError(60);try{for(var E=0;E<_;E++)o.tty.ops.put_char(o.tty,a[d+E])}catch{throw new I.ErrnoError(29)}return _&&(o.node.mtime=o.node.ctime=Date.now()),E}},default_tty_ops:{get_char(o){return Ke()},put_char(o,a){a===null||a===10?(w(Qt(o.output)),o.output=[]):a!=0&&o.output.push(a)},fsync(o){o.output?.length>0&&(w(Qt(o.output)),o.output=[])},ioctl_tcgets(o){return{c_iflag:25856,c_oflag:5,c_cflag:191,c_lflag:35387,c_cc:[3,28,127,21,4,0,1,0,17,19,26,0,18,15,23,22,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}},ioctl_tcsets(o,a,d){return 0},ioctl_tiocgwinsz(o){return[24,80]}},default_tty1_ops:{put_char(o,a){a===null||a===10?(M(Qt(o.output)),o.output=[]):a!=0&&o.output.push(a)},fsync(o){o.output?.length>0&&(M(Qt(o.output)),o.output=[])}}},Et=o=>{oe("internal error: mmapAlloc called but `emscripten_builtin_memalign` native symbol not exported")},Xe={ops_table:null,mount(o){return Xe.createNode(null,"/",16895,0)},createNode(o,a,d,_){if(I.isBlkdev(d)||I.isFIFO(d))throw new I.ErrnoError(63);Xe.ops_table||={dir:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr,lookup:Xe.node_ops.lookup,mknod:Xe.node_ops.mknod,rename:Xe.node_ops.rename,unlink:Xe.node_ops.unlink,rmdir:Xe.node_ops.rmdir,readdir:Xe.node_ops.readdir,symlink:Xe.node_ops.symlink},stream:{llseek:Xe.stream_ops.llseek}},file:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr},stream:{llseek:Xe.stream_ops.llseek,read:Xe.stream_ops.read,write:Xe.stream_ops.write,mmap:Xe.stream_ops.mmap,msync:Xe.stream_ops.msync}},link:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr,readlink:Xe.node_ops.readlink},stream:{}},chrdev:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr},stream:I.chrdev_stream_ops}};var S=I.createNode(o,a,d,_);return I.isDir(S.mode)?(S.node_ops=Xe.ops_table.dir.node,S.stream_ops=Xe.ops_table.dir.stream,S.contents={}):I.isFile(S.mode)?(S.node_ops=Xe.ops_table.file.node,S.stream_ops=Xe.ops_table.file.stream,S.usedBytes=0,S.contents=null):I.isLink(S.mode)?(S.node_ops=Xe.ops_table.link.node,S.stream_ops=Xe.ops_table.link.stream):I.isChrdev(S.mode)&&(S.node_ops=Xe.ops_table.chrdev.node,S.stream_ops=Xe.ops_table.chrdev.stream),S.atime=S.mtime=S.ctime=Date.now(),o&&(o.contents[a]=S,o.atime=o.mtime=o.ctime=S.atime),S},getFileDataAsTypedArray(o){return o.contents?o.contents.subarray?o.contents.subarray(0,o.usedBytes):new Uint8Array(o.contents):new Uint8Array(0)},expandFileStorage(o,a){var d=o.contents?o.contents.length:0;if(!(d>=a)){var _=1024*1024;a=Math.max(a,d*(d<_?2:1.125)>>>0),d!=0&&(a=Math.max(a,256));var S=o.contents;o.contents=new Uint8Array(a),o.usedBytes>0&&o.contents.set(S.subarray(0,o.usedBytes),0)}},resizeFileStorage(o,a){if(o.usedBytes!=a)if(a==0)o.contents=null,o.usedBytes=0;else{var d=o.contents;o.contents=new Uint8Array(a),d&&o.contents.set(d.subarray(0,Math.min(a,o.usedBytes))),o.usedBytes=a}},node_ops:{getattr(o){var a={};return a.dev=I.isChrdev(o.mode)?o.id:1,a.ino=o.id,a.mode=o.mode,a.nlink=1,a.uid=0,a.gid=0,a.rdev=o.rdev,I.isDir(o.mode)?a.size=4096:I.isFile(o.mode)?a.size=o.usedBytes:I.isLink(o.mode)?a.size=o.link.length:a.size=0,a.atime=new Date(o.atime),a.mtime=new Date(o.mtime),a.ctime=new Date(o.ctime),a.blksize=4096,a.blocks=Math.ceil(a.size/a.blksize),a},setattr(o,a){for(let d of["mode","atime","mtime","ctime"])a[d]!=null&&(o[d]=a[d]);a.size!==void 0&&Xe.resizeFileStorage(o,a.size)},lookup(o,a){throw new I.ErrnoError(44)},mknod(o,a,d,_){return Xe.createNode(o,a,d,_)},rename(o,a,d){var _;try{_=I.lookupNode(a,d)}catch{}if(_){if(I.isDir(o.mode))for(var S in _.contents)throw new I.ErrnoError(55);I.hashRemoveNode(_)}delete o.parent.contents[o.name],a.contents[d]=o,o.name=d,a.ctime=a.mtime=o.parent.ctime=o.parent.mtime=Date.now()},unlink(o,a){delete o.contents[a],o.ctime=o.mtime=Date.now()},rmdir(o,a){var d=I.lookupNode(o,a);for(var _ in d.contents)throw new I.ErrnoError(55);delete o.contents[a],o.ctime=o.mtime=Date.now()},readdir(o){return[".","..",...Object.keys(o.contents)]},symlink(o,a,d){var _=Xe.createNode(o,a,41471,0);return _.link=d,_},readlink(o){if(!I.isLink(o.mode))throw new I.ErrnoError(28);return o.link}},stream_ops:{read(o,a,d,_,S){var E=o.node.contents;if(S>=o.node.usedBytes)return 0;var D=Math.min(o.node.usedBytes-S,_);if(F(D>=0),D>8&&E.subarray)a.set(E.subarray(S,S+D),d);else for(var L=0;L<D;L++)a[d+L]=E[S+L];return D},write(o,a,d,_,S,E){if(F(!(a instanceof ArrayBuffer)),a.buffer===ce.buffer&&(E=!1),!_)return 0;var D=o.node;if(D.mtime=D.ctime=Date.now(),a.subarray&&(!D.contents||D.contents.subarray)){if(E)return F(S===0,"canOwn must imply no weird position inside the file"),D.contents=a.subarray(d,d+_),D.usedBytes=_,_;if(D.usedBytes===0&&S===0)return D.contents=a.slice(d,d+_),D.usedBytes=_,_;if(S+_<=D.usedBytes)return D.contents.set(a.subarray(d,d+_),S),_}if(Xe.expandFileStorage(D,S+_),D.contents.subarray&&a.subarray)D.contents.set(a.subarray(d,d+_),S);else for(var L=0;L<_;L++)D.contents[S+L]=a[d+L];return D.usedBytes=Math.max(D.usedBytes,S+_),_},llseek(o,a,d){var _=a;if(d===1?_+=o.position:d===2&&I.isFile(o.node.mode)&&(_+=o.node.usedBytes),_<0)throw new I.ErrnoError(28);return _},mmap(o,a,d,_,S){if(!I.isFile(o.node.mode))throw new I.ErrnoError(43);var E,D,L=o.node.contents;if(!(S&2)&&L&&L.buffer===ce.buffer)D=!1,E=L.byteOffset;else{if(D=!0,E=Et(a),!E)throw new I.ErrnoError(48);L&&((d>0||d+a<L.length)&&(L.subarray?L=L.subarray(d,d+a):L=Array.prototype.slice.call(L,d,d+a)),ce.set(L,E))}return{ptr:E,allocated:D}},msync(o,a,d,_,S){return Xe.stream_ops.write(o,a,0,_,d,!1),0}}},Ft=async o=>{var a=await x(o);return F(a,`Loading data file "${o}" failed (no arrayBuffer).`),new Uint8Array(a)},At=(...o)=>I.createDataFile(...o),et=o=>{for(var a=o;;){if(!N[o])return o;o=a+Math.random()}},Lt=[],bt=(o,a,d,_)=>{typeof Browser<"u"&&Browser.init();var S=!1;return Lt.forEach(E=>{S||E.canHandle(a)&&(E.handle(o,a,d,_),S=!0)}),S},ln=(o,a,d,_,S,E,D,L,z,J)=>{var ne=a?Ie.resolve(te.join2(o,a)):o,he=et(`cp ${ne}`);function pe(fe){function ve(Qe){J?.(),L||At(o,a,Qe,_,S,z),E?.(),ye(he)}bt(fe,ne,ve,()=>{D?.(),ye(he)})||ve(fe)}me(he),typeof d=="string"?Ft(d).then(pe,D):pe(d)},hr=o=>{var a={r:0,"r+":2,w:577,"w+":578,a:1089,"a+":1090},d=a[o];if(typeof d>"u")throw new Error(`Unknown file open mode: ${o}`);return d},en=(o,a)=>{var d=0;return o&&(d|=365),a&&(d|=146),d},Dr=o=>Hn(Yf(o)),Ut={EPERM:63,ENOENT:44,ESRCH:71,EINTR:27,EIO:29,ENXIO:60,E2BIG:1,ENOEXEC:45,EBADF:8,ECHILD:12,EAGAIN:6,EWOULDBLOCK:6,ENOMEM:48,EACCES:2,EFAULT:21,ENOTBLK:105,EBUSY:10,EEXIST:20,EXDEV:75,ENODEV:43,ENOTDIR:54,EISDIR:31,EINVAL:28,ENFILE:41,EMFILE:33,ENOTTY:59,ETXTBSY:74,EFBIG:22,ENOSPC:51,ESPIPE:70,EROFS:69,EMLINK:34,EPIPE:64,EDOM:18,ERANGE:68,ENOMSG:49,EIDRM:24,ECHRNG:106,EL2NSYNC:156,EL3HLT:107,EL3RST:108,ELNRNG:109,EUNATCH:110,ENOCSI:111,EL2HLT:112,EDEADLK:16,ENOLCK:46,EBADE:113,EBADR:114,EXFULL:115,ENOANO:104,EBADRQC:103,EBADSLT:102,EDEADLOCK:16,EBFONT:101,ENOSTR:100,ENODATA:116,ETIME:117,ENOSR:118,ENONET:119,ENOPKG:120,EREMOTE:121,ENOLINK:47,EADV:122,ESRMNT:123,ECOMM:124,EPROTO:65,EMULTIHOP:36,EDOTDOT:125,EBADMSG:9,ENOTUNIQ:126,EBADFD:127,EREMCHG:128,ELIBACC:129,ELIBBAD:130,ELIBSCN:131,ELIBMAX:132,ELIBEXEC:133,ENOSYS:52,ENOTEMPTY:55,ENAMETOOLONG:37,ELOOP:32,EOPNOTSUPP:138,EPFNOSUPPORT:139,ECONNRESET:15,ENOBUFS:42,EAFNOSUPPORT:5,EPROTOTYPE:67,ENOTSOCK:57,ENOPROTOOPT:50,ESHUTDOWN:140,ECONNREFUSED:14,EADDRINUSE:3,ECONNABORTED:13,ENETUNREACH:40,ENETDOWN:38,ETIMEDOUT:73,EHOSTDOWN:142,EHOSTUNREACH:23,EINPROGRESS:26,EALREADY:7,EDESTADDRREQ:17,EMSGSIZE:35,EPROTONOSUPPORT:66,ESOCKTNOSUPPORT:137,EADDRNOTAVAIL:4,ENETRESET:39,EISCONN:30,ENOTCONN:53,ETOOMANYREFS:141,EUSERS:136,EDQUOT:19,ESTALE:72,ENOTSUP:138,ENOMEDIUM:148,EILSEQ:25,EOVERFLOW:61,ECANCELED:11,ENOTRECOVERABLE:56,EOWNERDEAD:62,ESTRPIPE:135},I={root:null,mounts:[],devices:{},streams:[],nextInode:1,nameTable:null,currentPath:"/",initialized:!1,ignorePermissions:!0,filesystems:null,syncFSRequests:0,readFiles:{},ErrnoError:class extends Error{name="ErrnoError";constructor(o){super(Be?Dr(o):""),this.errno=o;for(var a in Ut)if(Ut[a]===o){this.code=a;break}}},FSStream:class{shared={};get object(){return this.node}set object(o){this.node=o}get isRead(){return(this.flags&2097155)!==1}get isWrite(){return(this.flags&2097155)!==0}get isAppend(){return this.flags&1024}get flags(){return this.shared.flags}set flags(o){this.shared.flags=o}get position(){return this.shared.position}set position(o){this.shared.position=o}},FSNode:class{node_ops={};stream_ops={};readMode=365;writeMode=146;mounted=null;constructor(o,a,d,_){o||(o=this),this.parent=o,this.mount=o.mount,this.id=I.nextInode++,this.name=a,this.mode=d,this.rdev=_,this.atime=this.mtime=this.ctime=Date.now()}get read(){return(this.mode&this.readMode)===this.readMode}set read(o){o?this.mode|=this.readMode:this.mode&=~this.readMode}get write(){return(this.mode&this.writeMode)===this.writeMode}set write(o){o?this.mode|=this.writeMode:this.mode&=~this.writeMode}get isFolder(){return I.isDir(this.mode)}get isDevice(){return I.isChrdev(this.mode)}},lookupPath(o,a={}){if(!o)throw new I.ErrnoError(44);a.follow_mount??=!0,te.isAbs(o)||(o=I.cwd()+"/"+o);e:for(var d=0;d<40;d++){for(var _=o.split("/").filter(J=>!!J),S=I.root,E="/",D=0;D<_.length;D++){var L=D===_.length-1;if(L&&a.parent)break;if(_[D]!=="."){if(_[D]===".."){if(E=te.dirname(E),I.isRoot(S)){o=E+"/"+_.slice(D+1).join("/");continue e}else S=S.parent;continue}E=te.join2(E,_[D]);try{S=I.lookupNode(S,_[D])}catch(J){if(J?.errno===44&&L&&a.noent_okay)return{path:E};throw J}if(I.isMountpoint(S)&&(!L||a.follow_mount)&&(S=S.mounted.root),I.isLink(S.mode)&&(!L||a.follow)){if(!S.node_ops.readlink)throw new I.ErrnoError(52);var z=S.node_ops.readlink(S);te.isAbs(z)||(z=te.dirname(E)+"/"+z),o=z+"/"+_.slice(D+1).join("/");continue e}}}return{path:E,node:S}}throw new I.ErrnoError(32)},getPath(o){for(var a;;){if(I.isRoot(o)){var d=o.mount.mountpoint;return a?d[d.length-1]!=="/"?`${d}/${a}`:d+a:d}a=a?`${o.name}/${a}`:o.name,o=o.parent}},hashName(o,a){for(var d=0,_=0;_<a.length;_++)d=(d<<5)-d+a.charCodeAt(_)|0;return(o+d>>>0)%I.nameTable.length},hashAddNode(o){var a=I.hashName(o.parent.id,o.name);o.name_next=I.nameTable[a],I.nameTable[a]=o},hashRemoveNode(o){var a=I.hashName(o.parent.id,o.name);if(I.nameTable[a]===o)I.nameTable[a]=o.name_next;else for(var d=I.nameTable[a];d;){if(d.name_next===o){d.name_next=o.name_next;break}d=d.name_next}},lookupNode(o,a){var d=I.mayLookup(o);if(d)throw new I.ErrnoError(d);for(var _=I.hashName(o.id,a),S=I.nameTable[_];S;S=S.name_next){var E=S.name;if(S.parent.id===o.id&&E===a)return S}return I.lookup(o,a)},createNode(o,a,d,_){F(typeof o=="object");var S=new I.FSNode(o,a,d,_);return I.hashAddNode(S),S},destroyNode(o){I.hashRemoveNode(o)},isRoot(o){return o===o.parent},isMountpoint(o){return!!o.mounted},isFile(o){return(o&61440)===32768},isDir(o){return(o&61440)===16384},isLink(o){return(o&61440)===40960},isChrdev(o){return(o&61440)===8192},isBlkdev(o){return(o&61440)===24576},isFIFO(o){return(o&61440)===4096},isSocket(o){return(o&49152)===49152},flagsToPermissionString(o){var a=["r","w","rw"][o&3];return o&512&&(a+="w"),a},nodePermissions(o,a){return I.ignorePermissions?0:a.includes("r")&&!(o.mode&292)||a.includes("w")&&!(o.mode&146)||a.includes("x")&&!(o.mode&73)?2:0},mayLookup(o){if(!I.isDir(o.mode))return 54;var a=I.nodePermissions(o,"x");return a||(o.node_ops.lookup?0:2)},mayCreate(o,a){if(!I.isDir(o.mode))return 54;try{var d=I.lookupNode(o,a);return 20}catch{}return I.nodePermissions(o,"wx")},mayDelete(o,a,d){var _;try{_=I.lookupNode(o,a)}catch(E){return E.errno}var S=I.nodePermissions(o,"wx");if(S)return S;if(d){if(!I.isDir(_.mode))return 54;if(I.isRoot(_)||I.getPath(_)===I.cwd())return 10}else if(I.isDir(_.mode))return 31;return 0},mayOpen(o,a){return o?I.isLink(o.mode)?32:I.isDir(o.mode)&&(I.flagsToPermissionString(a)!=="r"||a&576)?31:I.nodePermissions(o,I.flagsToPermissionString(a)):44},checkOpExists(o,a){if(!o)throw new I.ErrnoError(a);return o},MAX_OPEN_FDS:4096,nextfd(){for(var o=0;o<=I.MAX_OPEN_FDS;o++)if(!I.streams[o])return o;throw new I.ErrnoError(33)},getStreamChecked(o){var a=I.getStream(o);if(!a)throw new I.ErrnoError(8);return a},getStream:o=>I.streams[o],createStream(o,a=-1){return F(a>=-1),o=Object.assign(new I.FSStream,o),a==-1&&(a=I.nextfd()),o.fd=a,I.streams[a]=o,o},closeStream(o){I.streams[o]=null},dupStream(o,a=-1){var d=I.createStream(o,a);return d.stream_ops?.dup?.(d),d},doSetAttr(o,a,d){var _=o?.stream_ops.setattr,S=_?o:a;_??=a.node_ops.setattr,I.checkOpExists(_,63),_(S,d)},chrdev_stream_ops:{open(o){var a=I.getDevice(o.node.rdev);o.stream_ops=a.stream_ops,o.stream_ops.open?.(o)},llseek(){throw new I.ErrnoError(70)}},major:o=>o>>8,minor:o=>o&255,makedev:(o,a)=>o<<8|a,registerDevice(o,a){I.devices[o]={stream_ops:a}},getDevice:o=>I.devices[o],getMounts(o){for(var a=[],d=[o];d.length;){var _=d.pop();a.push(_),d.push(..._.mounts)}return a},syncfs(o,a){typeof o=="function"&&(a=o,o=!1),I.syncFSRequests++,I.syncFSRequests>1&&M(`warning: ${I.syncFSRequests} FS.syncfs operations in flight at once, probably just doing extra work`);var d=I.getMounts(I.root.mount),_=0;function S(D){return F(I.syncFSRequests>0),I.syncFSRequests--,a(D)}function E(D){if(D)return E.errored?void 0:(E.errored=!0,S(D));++_>=d.length&&S(null)}d.forEach(D=>{if(!D.type.syncfs)return E(null);D.type.syncfs(D,o,E)})},mount(o,a,d){if(typeof o=="string")throw o;var _=d==="/",S=!d,E;if(_&&I.root)throw new I.ErrnoError(10);if(!_&&!S){var D=I.lookupPath(d,{follow_mount:!1});if(d=D.path,E=D.node,I.isMountpoint(E))throw new I.ErrnoError(10);if(!I.isDir(E.mode))throw new I.ErrnoError(54)}var L={type:o,opts:a,mountpoint:d,mounts:[]},z=o.mount(L);return z.mount=L,L.root=z,_?I.root=z:E&&(E.mounted=L,E.mount&&E.mount.mounts.push(L)),z},unmount(o){var a=I.lookupPath(o,{follow_mount:!1});if(!I.isMountpoint(a.node))throw new I.ErrnoError(28);var d=a.node,_=d.mounted,S=I.getMounts(_);Object.keys(I.nameTable).forEach(D=>{for(var L=I.nameTable[D];L;){var z=L.name_next;S.includes(L.mount)&&I.destroyNode(L),L=z}}),d.mounted=null;var E=d.mount.mounts.indexOf(_);F(E!==-1),d.mount.mounts.splice(E,1)},lookup(o,a){return o.node_ops.lookup(o,a)},mknod(o,a,d){var _=I.lookupPath(o,{parent:!0}),S=_.node,E=te.basename(o);if(!E)throw new I.ErrnoError(28);if(E==="."||E==="..")throw new I.ErrnoError(20);var D=I.mayCreate(S,E);if(D)throw new I.ErrnoError(D);if(!S.node_ops.mknod)throw new I.ErrnoError(63);return S.node_ops.mknod(S,E,a,d)},statfs(o){return I.statfsNode(I.lookupPath(o,{follow:!0}).node)},statfsStream(o){return I.statfsNode(o.node)},statfsNode(o){var a={bsize:4096,frsize:4096,blocks:1e6,bfree:5e5,bavail:5e5,files:I.nextInode,ffree:I.nextInode-1,fsid:42,flags:2,namelen:255};return o.node_ops.statfs&&Object.assign(a,o.node_ops.statfs(o.mount.opts.root)),a},create(o,a=438){return a&=4095,a|=32768,I.mknod(o,a,0)},mkdir(o,a=511){return a&=1023,a|=16384,I.mknod(o,a,0)},mkdirTree(o,a){var d=o.split("/"),_="";for(var S of d)if(S){(_||te.isAbs(o))&&(_+="/"),_+=S;try{I.mkdir(_,a)}catch(E){if(E.errno!=20)throw E}}},mkdev(o,a,d){return typeof d>"u"&&(d=a,a=438),a|=8192,I.mknod(o,a,d)},symlink(o,a){if(!Ie.resolve(o))throw new I.ErrnoError(44);var d=I.lookupPath(a,{parent:!0}),_=d.node;if(!_)throw new I.ErrnoError(44);var S=te.basename(a),E=I.mayCreate(_,S);if(E)throw new I.ErrnoError(E);if(!_.node_ops.symlink)throw new I.ErrnoError(63);return _.node_ops.symlink(_,S,o)},rename(o,a){var d=te.dirname(o),_=te.dirname(a),S=te.basename(o),E=te.basename(a),D,L,z;if(D=I.lookupPath(o,{parent:!0}),L=D.node,D=I.lookupPath(a,{parent:!0}),z=D.node,!L||!z)throw new I.ErrnoError(44);if(L.mount!==z.mount)throw new I.ErrnoError(75);var J=I.lookupNode(L,S),ne=Ie.relative(o,_);if(ne.charAt(0)!==".")throw new I.ErrnoError(28);if(ne=Ie.relative(a,d),ne.charAt(0)!==".")throw new I.ErrnoError(55);var he;try{he=I.lookupNode(z,E)}catch{}if(J!==he){var pe=I.isDir(J.mode),fe=I.mayDelete(L,S,pe);if(fe)throw new I.ErrnoError(fe);if(fe=he?I.mayDelete(z,E,pe):I.mayCreate(z,E),fe)throw new I.ErrnoError(fe);if(!L.node_ops.rename)throw new I.ErrnoError(63);if(I.isMountpoint(J)||he&&I.isMountpoint(he))throw new I.ErrnoError(10);if(z!==L&&(fe=I.nodePermissions(L,"w"),fe))throw new I.ErrnoError(fe);I.hashRemoveNode(J);try{L.node_ops.rename(J,z,E),J.parent=z}catch(ve){throw ve}finally{I.hashAddNode(J)}}},rmdir(o){var a=I.lookupPath(o,{parent:!0}),d=a.node,_=te.basename(o),S=I.lookupNode(d,_),E=I.mayDelete(d,_,!0);if(E)throw new I.ErrnoError(E);if(!d.node_ops.rmdir)throw new I.ErrnoError(63);if(I.isMountpoint(S))throw new I.ErrnoError(10);d.node_ops.rmdir(d,_),I.destroyNode(S)},readdir(o){var a=I.lookupPath(o,{follow:!0}),d=a.node,_=I.checkOpExists(d.node_ops.readdir,54);return _(d)},unlink(o){var a=I.lookupPath(o,{parent:!0}),d=a.node;if(!d)throw new I.ErrnoError(44);var _=te.basename(o),S=I.lookupNode(d,_),E=I.mayDelete(d,_,!1);if(E)throw new I.ErrnoError(E);if(!d.node_ops.unlink)throw new I.ErrnoError(63);if(I.isMountpoint(S))throw new I.ErrnoError(10);d.node_ops.unlink(d,_),I.destroyNode(S)},readlink(o){var a=I.lookupPath(o),d=a.node;if(!d)throw new I.ErrnoError(44);if(!d.node_ops.readlink)throw new I.ErrnoError(28);return d.node_ops.readlink(d)},stat(o,a){var d=I.lookupPath(o,{follow:!a}),_=d.node,S=I.checkOpExists(_.node_ops.getattr,63);return S(_)},fstat(o){var a=I.getStreamChecked(o),d=a.node,_=a.stream_ops.getattr,S=_?a:d;return _??=d.node_ops.getattr,I.checkOpExists(_,63),_(S)},lstat(o){return I.stat(o,!0)},doChmod(o,a,d,_){I.doSetAttr(o,a,{mode:d&4095|a.mode&-4096,ctime:Date.now(),dontFollow:_})},chmod(o,a,d){var _;if(typeof o=="string"){var S=I.lookupPath(o,{follow:!d});_=S.node}else _=o;I.doChmod(null,_,a,d)},lchmod(o,a){I.chmod(o,a,!0)},fchmod(o,a){var d=I.getStreamChecked(o);I.doChmod(d,d.node,a,!1)},doChown(o,a,d){I.doSetAttr(o,a,{timestamp:Date.now(),dontFollow:d})},chown(o,a,d,_){var S;if(typeof o=="string"){var E=I.lookupPath(o,{follow:!_});S=E.node}else S=o;I.doChown(null,S,_)},lchown(o,a,d){I.chown(o,a,d,!0)},fchown(o,a,d){var _=I.getStreamChecked(o);I.doChown(_,_.node,!1)},doTruncate(o,a,d){if(I.isDir(a.mode))throw new I.ErrnoError(31);if(!I.isFile(a.mode))throw new I.ErrnoError(28);var _=I.nodePermissions(a,"w");if(_)throw new I.ErrnoError(_);I.doSetAttr(o,a,{size:d,timestamp:Date.now()})},truncate(o,a){if(a<0)throw new I.ErrnoError(28);var d;if(typeof o=="string"){var _=I.lookupPath(o,{follow:!0});d=_.node}else d=o;I.doTruncate(null,d,a)},ftruncate(o,a){var d=I.getStreamChecked(o);if(a<0||(d.flags&2097155)===0)throw new I.ErrnoError(28);I.doTruncate(d,d.node,a)},utime(o,a,d){var _=I.lookupPath(o,{follow:!0}),S=_.node,E=I.checkOpExists(S.node_ops.setattr,63);E(S,{atime:a,mtime:d})},open(o,a,d=438){if(o==="")throw new I.ErrnoError(44);a=typeof a=="string"?hr(a):a,a&64?d=d&4095|32768:d=0;var _,S;if(typeof o=="object")_=o;else{S=o.endsWith("/");var E=I.lookupPath(o,{follow:!(a&131072),noent_okay:!0});_=E.node,o=E.path}var D=!1;if(a&64)if(_){if(a&128)throw new I.ErrnoError(20)}else{if(S)throw new I.ErrnoError(31);_=I.mknod(o,d|511,0),D=!0}if(!_)throw new I.ErrnoError(44);if(I.isChrdev(_.mode)&&(a&=-513),a&65536&&!I.isDir(_.mode))throw new I.ErrnoError(54);if(!D){var L=I.mayOpen(_,a);if(L)throw new I.ErrnoError(L)}a&512&&!D&&I.truncate(_,0),a&=-131713;var z=I.createStream({node:_,path:I.getPath(_),flags:a,seekable:!0,position:0,stream_ops:_.stream_ops,ungotten:[],error:!1});return z.stream_ops.open&&z.stream_ops.open(z),D&&I.chmod(_,d&511),t.logReadFiles&&!(a&1)&&(o in I.readFiles||(I.readFiles[o]=1)),z},close(o){if(I.isClosed(o))throw new I.ErrnoError(8);o.getdents&&(o.getdents=null);try{o.stream_ops.close&&o.stream_ops.close(o)}catch(a){throw a}finally{I.closeStream(o.fd)}o.fd=null},isClosed(o){return o.fd===null},llseek(o,a,d){if(I.isClosed(o))throw new I.ErrnoError(8);if(!o.seekable||!o.stream_ops.llseek)throw new I.ErrnoError(70);if(d!=0&&d!=1&&d!=2)throw new I.ErrnoError(28);return o.position=o.stream_ops.llseek(o,a,d),o.ungotten=[],o.position},read(o,a,d,_,S){if(F(d>=0),_<0||S<0)throw new I.ErrnoError(28);if(I.isClosed(o))throw new I.ErrnoError(8);if((o.flags&2097155)===1)throw new I.ErrnoError(8);if(I.isDir(o.node.mode))throw new I.ErrnoError(31);if(!o.stream_ops.read)throw new I.ErrnoError(28);var E=typeof S<"u";if(!E)S=o.position;else if(!o.seekable)throw new I.ErrnoError(70);var D=o.stream_ops.read(o,a,d,_,S);return E||(o.position+=D),D},write(o,a,d,_,S,E){if(F(d>=0),_<0||S<0)throw new I.ErrnoError(28);if(I.isClosed(o))throw new I.ErrnoError(8);if((o.flags&2097155)===0)throw new I.ErrnoError(8);if(I.isDir(o.node.mode))throw new I.ErrnoError(31);if(!o.stream_ops.write)throw new I.ErrnoError(28);o.seekable&&o.flags&1024&&I.llseek(o,0,2);var D=typeof S<"u";if(!D)S=o.position;else if(!o.seekable)throw new I.ErrnoError(70);var L=o.stream_ops.write(o,a,d,_,S,E);return D||(o.position+=L),L},mmap(o,a,d,_,S){if((_&2)!==0&&(S&2)===0&&(o.flags&2097155)!==2)throw new I.ErrnoError(2);if((o.flags&2097155)===1)throw new I.ErrnoError(2);if(!o.stream_ops.mmap)throw new I.ErrnoError(43);if(!a)throw new I.ErrnoError(28);return o.stream_ops.mmap(o,a,d,_,S)},msync(o,a,d,_,S){return F(d>=0),o.stream_ops.msync?o.stream_ops.msync(o,a,d,_,S):0},ioctl(o,a,d){if(!o.stream_ops.ioctl)throw new I.ErrnoError(59);return o.stream_ops.ioctl(o,a,d)},readFile(o,a={}){if(a.flags=a.flags||0,a.encoding=a.encoding||"binary",a.encoding!=="utf8"&&a.encoding!=="binary")throw new Error(`Invalid encoding type "${a.encoding}"`);var d=I.open(o,a.flags),_=I.stat(o),S=_.size,E=new Uint8Array(S);return I.read(d,E,0,S,0),a.encoding==="utf8"&&(E=Qt(E)),I.close(d),E},writeFile(o,a,d={}){d.flags=d.flags||577;var _=I.open(o,d.flags,d.mode);if(typeof a=="string"&&(a=new Uint8Array(nt(a,!0))),ArrayBuffer.isView(a))I.write(_,a,0,a.byteLength,void 0,d.canOwn);else throw new Error("Unsupported data type");I.close(_)},cwd:()=>I.currentPath,chdir(o){var a=I.lookupPath(o,{follow:!0});if(a.node===null)throw new I.ErrnoError(44);if(!I.isDir(a.node.mode))throw new I.ErrnoError(54);var d=I.nodePermissions(a.node,"x");if(d)throw new I.ErrnoError(d);I.currentPath=a.path},createDefaultDirectories(){I.mkdir("/tmp"),I.mkdir("/home"),I.mkdir("/home/web_user")},createDefaultDevices(){I.mkdir("/dev"),I.registerDevice(I.makedev(1,3),{read:()=>0,write:(_,S,E,D,L)=>D,llseek:()=>0}),I.mkdev("/dev/null",I.makedev(1,3)),ot.register(I.makedev(5,0),ot.default_tty_ops),ot.register(I.makedev(6,0),ot.default_tty1_ops),I.mkdev("/dev/tty",I.makedev(5,0)),I.mkdev("/dev/tty1",I.makedev(6,0));var o=new Uint8Array(1024),a=0,d=()=>(a===0&&(we(o),a=o.byteLength),o[--a]);I.createDevice("/dev","random",d),I.createDevice("/dev","urandom",d),I.mkdir("/dev/shm"),I.mkdir("/dev/shm/tmp")},createSpecialDirectories(){I.mkdir("/proc");var o=I.mkdir("/proc/self");I.mkdir("/proc/self/fd"),I.mount({mount(){var a=I.createNode(o,"fd",16895,73);return a.stream_ops={llseek:Xe.stream_ops.llseek},a.node_ops={lookup(d,_){var S=+_,E=I.getStreamChecked(S),D={parent:null,mount:{mountpoint:"fake"},node_ops:{readlink:()=>E.path},id:S+1};return D.parent=D,D},readdir(){return Array.from(I.streams.entries()).filter(([d,_])=>_).map(([d,_])=>d.toString())}},a}},{},"/proc/self/fd")},createStandardStreams(o,a,d){o?I.createDevice("/dev","stdin",o):I.symlink("/dev/tty","/dev/stdin"),a?I.createDevice("/dev","stdout",null,a):I.symlink("/dev/tty","/dev/stdout"),d?I.createDevice("/dev","stderr",null,d):I.symlink("/dev/tty1","/dev/stderr");var _=I.open("/dev/stdin",0),S=I.open("/dev/stdout",1),E=I.open("/dev/stderr",1);F(_.fd===0,`invalid handle for stdin (${_.fd})`),F(S.fd===1,`invalid handle for stdout (${S.fd})`),F(E.fd===2,`invalid handle for stderr (${E.fd})`)},staticInit(){I.nameTable=new Array(4096),I.mount(Xe,{},"/"),I.createDefaultDirectories(),I.createDefaultDevices(),I.createSpecialDirectories(),I.filesystems={MEMFS:Xe}},init(o,a,d){F(!I.initialized,"FS.init was previously called. If you want to initialize later with custom parameters, remove any earlier calls (note that one is automatically added to the generated code)"),I.initialized=!0,o??=t.stdin,a??=t.stdout,d??=t.stderr,I.createStandardStreams(o,a,d)},quit(){I.initialized=!1,oh(0);for(var o of I.streams)o&&I.close(o)},findObject(o,a){var d=I.analyzePath(o,a);return d.exists?d.object:null},analyzePath(o,a){try{var d=I.lookupPath(o,{follow:!a});o=d.path}catch{}var _={isRoot:!1,exists:!1,error:0,name:null,path:null,object:null,parentExists:!1,parentPath:null,parentObject:null};try{var d=I.lookupPath(o,{parent:!0});_.parentExists=!0,_.parentPath=d.path,_.parentObject=d.node,_.name=te.basename(o),d=I.lookupPath(o,{follow:!a}),_.exists=!0,_.path=d.path,_.object=d.node,_.name=d.node.name,_.isRoot=d.path==="/"}catch(S){_.error=S.errno}return _},createPath(o,a,d,_){o=typeof o=="string"?o:I.getPath(o);for(var S=a.split("/").reverse();S.length;){var E=S.pop();if(E){var D=te.join2(o,E);try{I.mkdir(D)}catch(L){if(L.errno!=20)throw L}o=D}}return D},createFile(o,a,d,_,S){var E=te.join2(typeof o=="string"?o:I.getPath(o),a),D=en(_,S);return I.create(E,D)},createDataFile(o,a,d,_,S,E){var D=a;o&&(o=typeof o=="string"?o:I.getPath(o),D=a?te.join2(o,a):o);var L=en(_,S),z=I.create(D,L);if(d){if(typeof d=="string"){for(var J=new Array(d.length),ne=0,he=d.length;ne<he;++ne)J[ne]=d.charCodeAt(ne);d=J}I.chmod(z,L|146);var pe=I.open(z,577);I.write(pe,d,0,d.length,0,E),I.close(pe),I.chmod(z,L)}},createDevice(o,a,d,_){var S=te.join2(typeof o=="string"?o:I.getPath(o),a),E=en(!!d,!!_);I.createDevice.major??=64;var D=I.makedev(I.createDevice.major++,0);return I.registerDevice(D,{open(L){L.seekable=!1},close(L){_?.buffer?.length&&_(10)},read(L,z,J,ne,he){for(var pe=0,fe=0;fe<ne;fe++){var ve;try{ve=d()}catch{throw new I.ErrnoError(29)}if(ve===void 0&&pe===0)throw new I.ErrnoError(6);if(ve==null)break;pe++,z[J+fe]=ve}return pe&&(L.node.atime=Date.now()),pe},write(L,z,J,ne,he){for(var pe=0;pe<ne;pe++)try{_(z[J+pe])}catch{throw new I.ErrnoError(29)}return ne&&(L.node.mtime=L.node.ctime=Date.now()),pe}}),I.mkdev(S,E,D)},forceLoadFile(o){if(o.isDevice||o.isFolder||o.link||o.contents)return!0;if(typeof XMLHttpRequest<"u")throw new Error("Lazy loading should have been performed (contents set) in createLazyFile, but it was not. Lazy loading only works in web workers. Use --embed-file or --preload-file in emcc on the main thread.");try{o.contents=b(o.url),o.usedBytes=o.contents.length}catch{throw new I.ErrnoError(29)}},createLazyFile(o,a,d,_,S){class E{lengthKnown=!1;chunks=[];get(fe){if(!(fe>this.length-1||fe<0)){var ve=fe%this.chunkSize,Qe=fe/this.chunkSize|0;return this.getter(Qe)[ve]}}setDataGetter(fe){this.getter=fe}cacheLength(){var fe=new XMLHttpRequest;if(fe.open("HEAD",d,!1),fe.send(null),!(fe.status>=200&&fe.status<300||fe.status===304))throw new Error("Couldn't load "+d+". Status: "+fe.status);var ve=Number(fe.getResponseHeader("Content-length")),Qe,yt=(Qe=fe.getResponseHeader("Accept-Ranges"))&&Qe==="bytes",gt=(Qe=fe.getResponseHeader("Content-Encoding"))&&Qe==="gzip",Bt=1024*1024;yt||(Bt=ve);var Tt=(nn,Dn)=>{if(nn>Dn)throw new Error("invalid range ("+nn+", "+Dn+") or no bytes requested!");if(Dn>ve-1)throw new Error("only "+ve+" bytes available! programmer error!");var Nt=new XMLHttpRequest;if(Nt.open("GET",d,!1),ve!==Bt&&Nt.setRequestHeader("Range","bytes="+nn+"-"+Dn),Nt.responseType="arraybuffer",Nt.overrideMimeType&&Nt.overrideMimeType("text/plain; charset=x-user-defined"),Nt.send(null),!(Nt.status>=200&&Nt.status<300||Nt.status===304))throw new Error("Couldn't load "+d+". Status: "+Nt.status);return Nt.response!==void 0?new Uint8Array(Nt.response||[]):nt(Nt.responseText||"",!0)},En=this;En.setDataGetter(nn=>{var Dn=nn*Bt,Nt=(nn+1)*Bt-1;if(Nt=Math.min(Nt,ve-1),typeof En.chunks[nn]>"u"&&(En.chunks[nn]=Tt(Dn,Nt)),typeof En.chunks[nn]>"u")throw new Error("doXHR failed!");return En.chunks[nn]}),(gt||!ve)&&(Bt=ve=1,ve=this.getter(0).length,Bt=ve,w("LazyFiles on gzip forces download of the whole file when length is accessed")),this._length=ve,this._chunkSize=Bt,this.lengthKnown=!0}get length(){return this.lengthKnown||this.cacheLength(),this._length}get chunkSize(){return this.lengthKnown||this.cacheLength(),this._chunkSize}}if(typeof XMLHttpRequest<"u"){if(!r)throw"Cannot do synchronous binary XHRs outside webworkers in modern browsers. Use --embed-file or --preload-file in emcc";var D=new E,L={isDevice:!1,contents:D}}else var L={isDevice:!1,url:d};var z=I.createFile(o,a,L,_,S);L.contents?z.contents=L.contents:L.url&&(z.contents=null,z.url=L.url),Object.defineProperties(z,{usedBytes:{get:function(){return this.contents.length}}});var J={},ne=Object.keys(z.stream_ops);ne.forEach(pe=>{var fe=z.stream_ops[pe];J[pe]=(...ve)=>(I.forceLoadFile(z),fe(...ve))});function he(pe,fe,ve,Qe,yt){var gt=pe.node.contents;if(yt>=gt.length)return 0;var Bt=Math.min(gt.length-yt,Qe);if(F(Bt>=0),gt.slice)for(var Tt=0;Tt<Bt;Tt++)fe[ve+Tt]=gt[yt+Tt];else for(var Tt=0;Tt<Bt;Tt++)fe[ve+Tt]=gt.get(yt+Tt);return Bt}return J.read=(pe,fe,ve,Qe,yt)=>(I.forceLoadFile(z),he(pe,fe,ve,Qe,yt)),J.mmap=(pe,fe,ve,Qe,yt)=>{I.forceLoadFile(z);var gt=Et(fe);if(!gt)throw new I.ErrnoError(48);return he(pe,ce,gt,fe,ve),{ptr:gt,allocated:!0}},z.stream_ops=J,z},absolutePath(){oe("FS.absolutePath has been removed; use PATH_FS.resolve instead")},createFolder(){oe("FS.createFolder has been removed; use FS.mkdir instead")},createLink(){oe("FS.createLink has been removed; use FS.symlink instead")},joinPath(){oe("FS.joinPath has been removed; use PATH.join instead")},mmapAlloc(){oe("FS.mmapAlloc has been replaced by the top level function mmapAlloc")},standardizePath(){oe("FS.standardizePath has been removed; use PATH.normalize instead")}},vt={DEFAULT_POLLMASK:5,calculateAt(o,a,d){if(te.isAbs(a))return a;var _;if(o===-100)_=I.cwd();else{var S=vt.getStreamFromFD(o);_=S.path}if(a.length==0){if(!d)throw new I.ErrnoError(44);return _}return _+"/"+a},writeStat(o,a){de[o>>2]=a.dev,de[o+4>>2]=a.mode,Pe[o+8>>2]=a.nlink,de[o+12>>2]=a.uid,de[o+16>>2]=a.gid,de[o+20>>2]=a.rdev,He[o+24>>3]=BigInt(a.size),de[o+32>>2]=4096,de[o+36>>2]=a.blocks;var d=a.atime.getTime(),_=a.mtime.getTime(),S=a.ctime.getTime();return He[o+40>>3]=BigInt(Math.floor(d/1e3)),Pe[o+48>>2]=d%1e3*1e3*1e3,He[o+56>>3]=BigInt(Math.floor(_/1e3)),Pe[o+64>>2]=_%1e3*1e3*1e3,He[o+72>>3]=BigInt(Math.floor(S/1e3)),Pe[o+80>>2]=S%1e3*1e3*1e3,He[o+88>>3]=BigInt(a.ino),0},writeStatFs(o,a){de[o+4>>2]=a.bsize,de[o+40>>2]=a.bsize,de[o+8>>2]=a.blocks,de[o+12>>2]=a.bfree,de[o+16>>2]=a.bavail,de[o+20>>2]=a.files,de[o+24>>2]=a.ffree,de[o+28>>2]=a.fsid,de[o+44>>2]=a.flags,de[o+36>>2]=a.namelen},doMsync(o,a,d,_,S){if(!I.isFile(a.node.mode))throw new I.ErrnoError(43);if(_&2)return 0;var E=be.slice(o,o+d);I.msync(a,E,S,d,_)},getStreamFromFD(o){var a=I.getStreamChecked(o);return a},varargs:void 0,getStr(o){var a=Hn(o);return a}};function tn(o,a,d){try{var _=vt.getStreamFromFD(o);if(F(!d),_.fd===a)return-28;if(a<0||a>=I.MAX_OPEN_FDS)return-8;var S=I.getStream(a);return S&&I.close(S),I.dupStream(_,a).fd}catch(E){if(typeof I>"u"||E.name!=="ErrnoError")throw E;return-E.errno}}var Wt=()=>{F(vt.varargs!=null);var o=de[+vt.varargs>>2];return vt.varargs+=4,o},_i=Wt;function Hi(o,a,d){vt.varargs=d;try{var _=vt.getStreamFromFD(o);switch(a){case 0:{var S=Wt();if(S<0)return-28;for(;I.streams[S];)S++;var E;return E=I.dupStream(_,S),E.fd}case 1:case 2:return 0;case 3:return _.flags;case 4:{var S=Wt();return _.flags|=S,0}case 12:{var S=_i(),D=0;return We[S+D>>1]=2,0}case 13:case 14:return 0}return-28}catch(L){if(typeof I>"u"||L.name!=="ErrnoError")throw L;return-L.errno}}function og(o,a){try{return vt.writeStat(a,I.fstat(o))}catch(d){if(typeof I>"u"||d.name!=="ErrnoError")throw d;return-d.errno}}function ag(o,a,d){vt.varargs=d;try{var _=vt.getStreamFromFD(o);switch(a){case 21509:return _.tty?0:-59;case 21505:{if(!_.tty)return-59;if(_.tty.ops.ioctl_tcgets){var S=_.tty.ops.ioctl_tcgets(_),E=_i();de[E>>2]=S.c_iflag||0,de[E+4>>2]=S.c_oflag||0,de[E+8>>2]=S.c_cflag||0,de[E+12>>2]=S.c_lflag||0;for(var D=0;D<32;D++)ce[E+D+17]=S.c_cc[D]||0;return 0}return 0}case 21510:case 21511:case 21512:return _.tty?0:-59;case 21506:case 21507:case 21508:{if(!_.tty)return-59;if(_.tty.ops.ioctl_tcsets){for(var E=_i(),L=de[E>>2],z=de[E+4>>2],J=de[E+8>>2],ne=de[E+12>>2],he=[],D=0;D<32;D++)he.push(ce[E+D+17]);return _.tty.ops.ioctl_tcsets(_.tty,a,{c_iflag:L,c_oflag:z,c_cflag:J,c_lflag:ne,c_cc:he})}return 0}case 21519:{if(!_.tty)return-59;var E=_i();return de[E>>2]=0,0}case 21520:return _.tty?-28:-59;case 21531:{var E=_i();return I.ioctl(_,a,E)}case 21523:{if(!_.tty)return-59;if(_.tty.ops.ioctl_tiocgwinsz){var pe=_.tty.ops.ioctl_tiocgwinsz(_.tty),E=_i();We[E>>1]=pe[0],We[E+2>>1]=pe[1]}return 0}case 21524:return _.tty?0:-59;case 21515:return _.tty?0:-59;default:return-28}}catch(fe){if(typeof I>"u"||fe.name!=="ErrnoError")throw fe;return-fe.errno}}function cg(o,a){try{return o=vt.getStr(o),vt.writeStat(a,I.lstat(o))}catch(d){if(typeof I>"u"||d.name!=="ErrnoError")throw d;return-d.errno}}function lg(o,a,d,_){try{a=vt.getStr(a);var S=_&256,E=_&4096;return _=_&-6401,F(!_,`unknown flags in __syscall_newfstatat: ${_}`),a=vt.calculateAt(o,a,E),vt.writeStat(d,S?I.lstat(a):I.stat(a))}catch(D){if(typeof I>"u"||D.name!=="ErrnoError")throw D;return-D.errno}}function hg(o,a,d,_){vt.varargs=_;try{a=vt.getStr(a),a=vt.calculateAt(o,a);var S=_?Wt():0;return I.open(a,d,S).fd}catch(E){if(typeof I>"u"||E.name!=="ErrnoError")throw E;return-E.errno}}function ug(o,a){try{return o=vt.getStr(o),vt.writeStat(a,I.stat(o))}catch(d){if(typeof I>"u"||d.name!=="ErrnoError")throw d;return-d.errno}}var fg=()=>oe("native code called abort()"),Xt=o=>{for(var a="";;){var d=be[o++];if(!d)return a;a+=String.fromCharCode(d)}},cs={},Fr={},ma={},io=class extends Error{constructor(a){super(a),this.name="BindingError"}},xt=o=>{throw new io(o)};function dg(o,a,d={}){var _=a.name;if(o||xt(`type "${_}" must have a positive integer typeid pointer`),Fr.hasOwnProperty(o)){if(d.ignoreDuplicateRegistrations)return;xt(`Cannot register type '${_}' twice`)}if(Fr[o]=a,delete ma[o],cs.hasOwnProperty(o)){var S=cs[o];delete cs[o],S.forEach(E=>E())}}function Wn(o,a,d={}){if(a.argPackAdvance===void 0)throw new TypeError("registerType registeredInstance requires argPackAdvance");return dg(o,a,d)}var yf=(o,a,d)=>{switch(a){case 1:return d?_=>ce[_]:_=>be[_];case 2:return d?_=>We[_>>1]:_=>Ce[_>>1];case 4:return d?_=>de[_>>2]:_=>Pe[_>>2];case 8:return d?_=>He[_>>3]:_=>je[_>>3];default:throw new TypeError(`invalid integer width (${a}): ${o}`)}},Lr=o=>{if(o===null)return"null";var a=typeof o;return a==="object"||a==="array"||a==="function"?o.toString():""+o},xf=(o,a,d,_)=>{if(a<d||a>_)throw new TypeError(`Passing a number "${Lr(a)}" from JS side to C/C++ side to an argument of type "${o}", which is outside the valid range [${d}, ${_}]!`)},pg=(o,a,d,_,S)=>{a=Xt(a);let E=_===0n,D=L=>L;if(E){let L=d*8;D=z=>BigInt.asUintN(L,z),S=D(S)}Wn(o,{name:a,fromWireType:D,toWireType:(L,z)=>{if(typeof z=="number")z=BigInt(z);else if(typeof z!="bigint")throw new TypeError(`Cannot convert "${Lr(z)}" to ${this.name}`);return xf(a,z,_,S),z},argPackAdvance:vi,readValueFromPointer:yf(a,d,!E),destructorFunction:null})},vi=8,mg=(o,a,d,_)=>{a=Xt(a),Wn(o,{name:a,fromWireType:function(S){return!!S},toWireType:function(S,E){return E?d:_},argPackAdvance:vi,readValueFromPointer:function(S){return this.fromWireType(be[S])},destructorFunction:null})},gg=o=>({count:o.count,deleteScheduled:o.deleteScheduled,preservePointerOnDelete:o.preservePointerOnDelete,ptr:o.ptr,ptrType:o.ptrType,smartPtr:o.smartPtr,smartPtrType:o.smartPtrType}),Zl=o=>{function a(d){return d.$$.ptrType.registeredClass.name}xt(a(o)+" instance already deleted")},Jl=!1,Sf=o=>{},_g=o=>{o.smartPtr?o.smartPtrType.rawDestructor(o.smartPtr):o.ptrType.registeredClass.rawDestructor(o.ptr)},bf=o=>{o.count.value-=1;var a=o.count.value===0;a&&_g(o)},Mf=(o,a,d)=>{if(a===d)return o;if(d.baseClass===void 0)return null;var _=Mf(o,a,d.baseClass);return _===null?null:d.downcast(_)},wf={},vg={},yg=(o,a)=>{for(a===void 0&&xt("ptr should not be undefined");o.baseClass;)a=o.upcast(a),o=o.baseClass;return a},xg=(o,a)=>(a=yg(o,a),vg[a]),Sg=class extends Error{constructor(a){super(a),this.name="InternalError"}},ga=o=>{throw new Sg(o)},_a=(o,a)=>{(!a.ptrType||!a.ptr)&&ga("makeClassHandle requires ptr and ptrType");var d=!!a.smartPtrType,_=!!a.smartPtr;return d!==_&&ga("Both smartPtrType and smartPtr must be specified"),a.count={value:1},ro(Object.create(o,{$$:{value:a,writable:!0}}))};function Ef(o){var a=this.getPointee(o);if(!a)return this.destructor(o),null;var d=xg(this.registeredClass,a);if(d!==void 0){if(d.$$.count.value===0)return d.$$.ptr=a,d.$$.smartPtr=o,d.clone();var _=d.clone();return this.destructor(o),_}function S(){return this.isSmartPointer?_a(this.registeredClass.instancePrototype,{ptrType:this.pointeeType,ptr:a,smartPtrType:this,smartPtr:o}):_a(this.registeredClass.instancePrototype,{ptrType:this,ptr:o})}var E=this.registeredClass.getActualType(a),D=wf[E];if(!D)return S.call(this);var L;this.isConst?L=D.constPointerType:L=D.pointerType;var z=Mf(a,this.registeredClass,L.registeredClass);return z===null?S.call(this):this.isSmartPointer?_a(L.registeredClass.instancePrototype,{ptrType:L,ptr:z,smartPtrType:this,smartPtr:o}):_a(L.registeredClass.instancePrototype,{ptrType:L,ptr:z})}var ro=o=>typeof FinalizationRegistry>"u"?(ro=a=>a,o):(Jl=new FinalizationRegistry(a=>{console.warn(a.leakWarning),bf(a.$$)}),ro=a=>{var d=a.$$,_=!!d.smartPtr;if(_){var S={$$:d},E=d.ptrType.registeredClass,D=new Error(`Embind found a leaked C++ instance ${E.name} <${ze(d.ptr)}>.
We'll free it automatically in this case, but this functionality is not reliable across various environments.
Make sure to invoke .delete() manually once you're done with the instance instead.
Originally allocated`);"captureStackTrace"in Error&&Error.captureStackTrace(D,Ef),S.leakWarning=D.stack.replace(/^Error: /,""),Jl.register(a,S,a)}return a},Sf=a=>Jl.unregister(a),ro(o)),va=[],bg=()=>{for(;va.length;){var o=va.pop();o.$$.deleteScheduled=!1,o.delete()}},Tf,Mg=()=>{let o=ya.prototype;Object.assign(o,{isAliasOf(d){if(!(this instanceof ya)||!(d instanceof ya))return!1;var _=this.$$.ptrType.registeredClass,S=this.$$.ptr;d.$$=d.$$;for(var E=d.$$.ptrType.registeredClass,D=d.$$.ptr;_.baseClass;)S=_.upcast(S),_=_.baseClass;for(;E.baseClass;)D=E.upcast(D),E=E.baseClass;return _===E&&S===D},clone(){if(this.$$.ptr||Zl(this),this.$$.preservePointerOnDelete)return this.$$.count.value+=1,this;var d=ro(Object.create(Object.getPrototypeOf(this),{$$:{value:gg(this.$$)}}));return d.$$.count.value+=1,d.$$.deleteScheduled=!1,d},delete(){this.$$.ptr||Zl(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&xt("Object already scheduled for deletion"),Sf(this),bf(this.$$),this.$$.preservePointerOnDelete||(this.$$.smartPtr=void 0,this.$$.ptr=void 0)},isDeleted(){return!this.$$.ptr},deleteLater(){return this.$$.ptr||Zl(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&xt("Object already scheduled for deletion"),va.push(this),va.length===1&&Tf&&Tf(bg),this.$$.deleteScheduled=!0,this}});let a=Symbol.dispose;a&&(o[a]=o.delete)};function ya(){}var xa=(o,a)=>Object.defineProperty(a,"name",{value:o}),jl=(o,a,d)=>{if(o[a].overloadTable===void 0){var _=o[a];o[a]=function(...S){return o[a].overloadTable.hasOwnProperty(S.length)||xt(`Function '${d}' called with an invalid number of arguments (${S.length}) - expects one of (${o[a].overloadTable})!`),o[a].overloadTable[S.length].apply(this,S)},o[a].overloadTable=[],o[a].overloadTable[_.argCount]=_}},Kl=(o,a,d)=>{t.hasOwnProperty(o)?((d===void 0||t[o].overloadTable!==void 0&&t[o].overloadTable[d]!==void 0)&&xt(`Cannot register public name '${o}' twice`),jl(t,o,o),t[o].overloadTable.hasOwnProperty(d)&&xt(`Cannot register multiple overloads of a function with the same number of arguments (${d})!`),t[o].overloadTable[d]=a):(t[o]=a,t[o].argCount=d)},wg=48,Eg=57,Tg=o=>{F(typeof o=="string"),o=o.replace(/[^a-zA-Z0-9_]/g,"$");var a=o.charCodeAt(0);return a>=wg&&a<=Eg?`_${o}`:o};function Ag(o,a,d,_,S,E,D,L){this.name=o,this.constructor=a,this.instancePrototype=d,this.rawDestructor=_,this.baseClass=S,this.getActualType=E,this.upcast=D,this.downcast=L,this.pureVirtualFunctions=[]}var Sa=(o,a,d)=>{for(;a!==d;)a.upcast||xt(`Expected null or instance of ${d.name}, got an instance of ${a.name}`),o=a.upcast(o),a=a.baseClass;return o};function Cg(o,a){if(a===null)return this.isReference&&xt(`null is not a valid ${this.name}`),0;a.$$||xt(`Cannot pass "${Lr(a)}" as a ${this.name}`),a.$$.ptr||xt(`Cannot pass deleted object as a pointer of type ${this.name}`);var d=a.$$.ptrType.registeredClass,_=Sa(a.$$.ptr,d,this.registeredClass);return _}function Rg(o,a){var d;if(a===null)return this.isReference&&xt(`null is not a valid ${this.name}`),this.isSmartPointer?(d=this.rawConstructor(),o!==null&&o.push(this.rawDestructor,d),d):0;(!a||!a.$$)&&xt(`Cannot pass "${Lr(a)}" as a ${this.name}`),a.$$.ptr||xt(`Cannot pass deleted object as a pointer of type ${this.name}`),!this.isConst&&a.$$.ptrType.isConst&&xt(`Cannot convert argument of type ${a.$$.smartPtrType?a.$$.smartPtrType.name:a.$$.ptrType.name} to parameter type ${this.name}`);var _=a.$$.ptrType.registeredClass;if(d=Sa(a.$$.ptr,_,this.registeredClass),this.isSmartPointer)switch(a.$$.smartPtr===void 0&&xt("Passing raw pointer to smart pointer is illegal"),this.sharingPolicy){case 0:a.$$.smartPtrType===this?d=a.$$.smartPtr:xt(`Cannot convert argument of type ${a.$$.smartPtrType?a.$$.smartPtrType.name:a.$$.ptrType.name} to parameter type ${this.name}`);break;case 1:d=a.$$.smartPtr;break;case 2:if(a.$$.smartPtrType===this)d=a.$$.smartPtr;else{var S=a.clone();d=this.rawShare(d,Ht.toHandle(()=>S.delete())),o!==null&&o.push(this.rawDestructor,d)}break;default:xt("Unsupporting sharing policy")}return d}function Pg(o,a){if(a===null)return this.isReference&&xt(`null is not a valid ${this.name}`),0;a.$$||xt(`Cannot pass "${Lr(a)}" as a ${this.name}`),a.$$.ptr||xt(`Cannot pass deleted object as a pointer of type ${this.name}`),a.$$.ptrType.isConst&&xt(`Cannot convert argument of type ${a.$$.ptrType.name} to parameter type ${this.name}`);var d=a.$$.ptrType.registeredClass,_=Sa(a.$$.ptr,d,this.registeredClass);return _}function ba(o){return this.fromWireType(Pe[o>>2])}var Ig=()=>{Object.assign(Ma.prototype,{getPointee(o){return this.rawGetPointee&&(o=this.rawGetPointee(o)),o},destructor(o){this.rawDestructor?.(o)},argPackAdvance:vi,readValueFromPointer:ba,fromWireType:Ef})};function Ma(o,a,d,_,S,E,D,L,z,J,ne){this.name=o,this.registeredClass=a,this.isReference=d,this.isConst=_,this.isSmartPointer=S,this.pointeeType=E,this.sharingPolicy=D,this.rawGetPointee=L,this.rawConstructor=z,this.rawShare=J,this.rawDestructor=ne,!S&&a.baseClass===void 0?_?(this.toWireType=Cg,this.destructorFunction=null):(this.toWireType=Pg,this.destructorFunction=null):this.toWireType=Rg}var Af=(o,a,d)=>{t.hasOwnProperty(o)||ga("Replacing nonexistent public symbol"),t[o].overloadTable!==void 0&&d!==void 0?t[o].overloadTable[d]=a:(t[o]=a,t[o].argCount=d)},Cf=[],wa,Se=o=>{var a=Cf[o];return a||(Cf[o]=a=wa.get(o)),F(wa.get(o)==a,"JavaScript-side Wasm function table mirror is out of date!"),a},yi=(o,a,d=!1)=>{F(!d,"Async bindings are only supported with JSPI."),o=Xt(o);function _(){var E=Se(a);return E}var S=_();return typeof S!="function"&&xt(`unknown function pointer with signature ${o}: ${a}`),S};class Dg extends Error{}var Rf=o=>{var a=$f(o),d=Xt(a);return ei(a),d},Ur=(o,a)=>{var d=[],_={};function S(E){if(!_[E]&&!Fr[E]){if(ma[E]){ma[E].forEach(S);return}d.push(E),_[E]=!0}}throw a.forEach(S),new Dg(`${o}: `+d.map(Rf).join([", "]))},Qn=(o,a,d)=>{o.forEach(L=>ma[L]=a);function _(L){var z=d(L);z.length!==o.length&&ga("Mismatched type converter count");for(var J=0;J<o.length;++J)Wn(o[J],z[J])}var S=new Array(a.length),E=[],D=0;a.forEach((L,z)=>{Fr.hasOwnProperty(L)?S[z]=Fr[L]:(E.push(L),cs.hasOwnProperty(L)||(cs[L]=[]),cs[L].push(()=>{S[z]=Fr[L],++D,D===E.length&&_(S)}))}),E.length===0&&_(S)},Fg=(o,a,d,_,S,E,D,L,z,J,ne,he,pe)=>{ne=Xt(ne),E=yi(S,E),L&&=yi(D,L),J&&=yi(z,J),pe=yi(he,pe);var fe=Tg(ne);Kl(fe,function(){Ur(`Cannot construct ${ne} due to unbound types`,[_])}),Qn([o,a,d],_?[_]:[],ve=>{ve=ve[0];var Qe,yt;_?(Qe=ve.registeredClass,yt=Qe.instancePrototype):yt=ya.prototype;var gt=xa(ne,function(...Nt){if(Object.getPrototypeOf(this)!==Bt)throw new io(`Use 'new' to construct ${ne}`);if(Tt.constructor_body===void 0)throw new io(`${ne} has no accessible constructor`);var ao=Tt.constructor_body[Nt.length];if(ao===void 0)throw new io(`Tried to invoke ctor of ${ne} with invalid number of parameters (${Nt.length}) - expected (${Object.keys(Tt.constructor_body).toString()}) parameters instead!`);return ao.apply(this,Nt)}),Bt=Object.create(yt,{constructor:{value:gt}});gt.prototype=Bt;var Tt=new Ag(ne,gt,Bt,pe,Qe,E,L,J);Tt.baseClass&&(Tt.baseClass.__derivedClasses??=[],Tt.baseClass.__derivedClasses.push(Tt));var En=new Ma(ne,Tt,!0,!1,!1),nn=new Ma(ne+"*",Tt,!1,!1,!1),Dn=new Ma(ne+" const*",Tt,!1,!0,!1);return wf[o]={pointerType:nn,constPointerType:Dn},Af(fe,gt),[En,nn,Dn]})},Ql=o=>{for(;o.length;){var a=o.pop(),d=o.pop();d(a)}};function Pf(o){for(var a=1;a<o.length;++a)if(o[a]!==null&&o[a].destructorFunction===void 0)return!0;return!1}function Lg(o,a,d,_,S){if(o<a||o>d){var E=a==d?a:`${a} to ${d}`;S(`function ${_} called with ${o} arguments, expected ${E}`)}}function Ug(o,a,d,_){var S=Pf(o),E=o.length-2,D=[],L=["fn"];a&&L.push("thisWired");for(var z=0;z<E;++z)D.push(`arg${z}`),L.push(`arg${z}Wired`);D=D.join(","),L=L.join(",");var J=`return function (${D}) {
`;J+=`checkArgCount(arguments.length, minArgs, maxArgs, humanName, throwBindingError);
`,S&&(J+=`var destructors = [];
`);var ne=S?"destructors":"null",he=["humanName","throwBindingError","invoker","fn","runDestructors","retType","classParam"];a&&(J+=`var thisWired = classParam['toWireType'](${ne}, this);
`);for(var z=0;z<E;++z)J+=`var arg${z}Wired = argType${z}['toWireType'](${ne}, arg${z});
`,he.push(`argType${z}`);if(J+=(d||_?"var rv = ":"")+`invoker(${L});
`,S)J+=`runDestructors(destructors);
`;else for(var z=a?1:2;z<o.length;++z){var pe=z===1?"thisWired":"arg"+(z-2)+"Wired";o[z].destructorFunction!==null&&(J+=`${pe}_dtor(${pe});
`,he.push(`${pe}_dtor`))}return d&&(J+=`var ret = retType['fromWireType'](rv);
return ret;
`),J+=`}
`,he.push("checkArgCount","minArgs","maxArgs"),J=`if (arguments.length !== ${he.length}){ throw new Error(humanName + "Expected ${he.length} closure arguments " + arguments.length + " given."); }
${J}`,[he,J]}function Ng(o){for(var a=o.length-2,d=o.length-1;d>=2&&o[d].optional;--d)a--;return a}function Ea(o,a,d,_,S,E){var D=a.length;D<2&&xt("argTypes array size mismatch! Must at least get return value and 'this' types!"),F(!E,"Async bindings are only supported with JSPI.");for(var L=a[1]!==null&&d!==null,z=Pf(a),J=a[0].name!=="void",ne=D-2,he=Ng(a),pe=[o,xt,_,S,Ql,a[0],a[1]],fe=0;fe<D-2;++fe)pe.push(a[fe+2]);if(!z)for(var fe=L?1:2;fe<a.length;++fe)a[fe].destructorFunction!==null&&pe.push(a[fe].destructorFunction);pe.push(Lg,he,ne);let[ve,Qe]=Ug(a,L,J,E);var yt=new Function(...ve,Qe)(...pe);return xa(o,yt)}var Ta=(o,a)=>{for(var d=[],_=0;_<o;_++)d.push(Pe[a+_*4>>2]);return d},eh=o=>{o=o.trim();let a=o.indexOf("(");return a===-1?o:(F(o.endsWith(")"),"Parentheses for argument names should match."),o.slice(0,a))},Og=(o,a,d,_,S,E,D,L,z)=>{var J=Ta(d,_);a=Xt(a),a=eh(a),E=yi(S,E,L),Qn([],[o],ne=>{ne=ne[0];var he=`${ne.name}.${a}`;function pe(){Ur(`Cannot call ${he} due to unbound types`,J)}a.startsWith("@@")&&(a=Symbol[a.substring(2)]);var fe=ne.registeredClass.constructor;return fe[a]===void 0?(pe.argCount=d-1,fe[a]=pe):(jl(fe,a,he),fe[a].overloadTable[d-1]=pe),Qn([],J,ve=>{var Qe=[ve[0],null].concat(ve.slice(1)),yt=Ea(he,Qe,null,E,D,L);if(fe[a].overloadTable===void 0?(yt.argCount=d-1,fe[a]=yt):fe[a].overloadTable[d-1]=yt,ne.registeredClass.__derivedClasses)for(let gt of ne.registeredClass.__derivedClasses)gt.constructor.hasOwnProperty(a)||(gt.constructor[a]=yt);return[]}),[]})},kg=(o,a,d,_,S,E)=>{F(a>0);var D=Ta(a,d);S=yi(_,S),Qn([],[o],L=>{L=L[0];var z=`constructor ${L.name}`;if(L.registeredClass.constructor_body===void 0&&(L.registeredClass.constructor_body=[]),L.registeredClass.constructor_body[a-1]!==void 0)throw new io(`Cannot register multiple constructors with identical number of parameters (${a-1}) for class '${L.name}'! Overload resolution is currently only performed using the parameter count, not actual type info!`);return L.registeredClass.constructor_body[a-1]=()=>{Ur(`Cannot construct ${L.name} due to unbound types`,D)},Qn([],D,J=>(J.splice(1,0,null),L.registeredClass.constructor_body[a-1]=Ea(z,J,null,S,E),[])),[]})},Bg=(o,a,d,_,S,E,D,L,z,J)=>{var ne=Ta(d,_);a=Xt(a),a=eh(a),E=yi(S,E,z),Qn([],[o],he=>{he=he[0];var pe=`${he.name}.${a}`;a.startsWith("@@")&&(a=Symbol[a.substring(2)]),L&&he.registeredClass.pureVirtualFunctions.push(a);function fe(){Ur(`Cannot call ${pe} due to unbound types`,ne)}var ve=he.registeredClass.instancePrototype,Qe=ve[a];return Qe===void 0||Qe.overloadTable===void 0&&Qe.className!==he.name&&Qe.argCount===d-2?(fe.argCount=d-2,fe.className=he.name,ve[a]=fe):(jl(ve,a,pe),ve[a].overloadTable[d-2]=fe),Qn([],ne,yt=>{var gt=Ea(pe,yt,he,E,D,z);return ve[a].overloadTable===void 0?(gt.argCount=d-2,ve[a]=gt):ve[a].overloadTable[d-2]=gt,[]}),[]})},If=(o,a,d)=>(o instanceof Object||xt(`${d} with invalid "this": ${o}`),o instanceof a.registeredClass.constructor||xt(`${d} incompatible with "this" of type ${o.constructor.name}`),o.$$.ptr||xt(`cannot call emscripten binding method ${d} on deleted object`),Sa(o.$$.ptr,o.$$.ptrType.registeredClass,a.registeredClass)),zg=(o,a,d,_,S,E,D,L,z,J)=>{a=Xt(a),S=yi(_,S),Qn([],[o],ne=>{ne=ne[0];var he=`${ne.name}.${a}`,pe={get(){Ur(`Cannot access ${he} due to unbound types`,[d,D])},enumerable:!0,configurable:!0};return z?pe.set=()=>Ur(`Cannot access ${he} due to unbound types`,[d,D]):pe.set=fe=>xt(he+" is a read-only property"),Object.defineProperty(ne.registeredClass.instancePrototype,a,pe),Qn([],z?[d,D]:[d],fe=>{var ve=fe[0],Qe={get(){var gt=If(this,ne,he+" getter");return ve.fromWireType(S(E,gt))},enumerable:!0};if(z){z=yi(L,z);var yt=fe[1];Qe.set=function(gt){var Bt=If(this,ne,he+" setter"),Tt=[];z(J,Bt,yt.toWireType(Tt,gt)),Ql(Tt)}}return Object.defineProperty(ne.registeredClass.instancePrototype,a,Qe),[]}),[]})},Vg=(o,a,d)=>{o=Xt(o),Qn([],[a],_=>(_=_[0],t[o]=_.fromWireType(d),[]))},Df=[],xi=[0,1,,1,null,1,!0,1,!1,1],th=o=>{o>9&&--xi[o+1]===0&&(F(xi[o]!==void 0,"Decref for unallocated handle."),xi[o]=void 0,Df.push(o))},Ht={toValue:o=>(o||xt(`Cannot use deleted val. handle = ${o}`),F(o===2||xi[o]!==void 0&&o%2===0,`invalid handle: ${o}`),xi[o]),toHandle:o=>{switch(o){case void 0:return 2;case null:return 4;case!0:return 6;case!1:return 8;default:{let a=Df.pop()||xi.length;return xi[a]=o,xi[a+1]=1,a}}}},Ff={name:"emscripten::val",fromWireType:o=>{var a=Ht.toValue(o);return th(o),a},toWireType:(o,a)=>Ht.toHandle(a),argPackAdvance:vi,readValueFromPointer:ba,destructorFunction:null},Lf=o=>Wn(o,Ff),Hg=(o,a,d)=>{switch(a){case 1:return d?function(_){return this.fromWireType(ce[_])}:function(_){return this.fromWireType(be[_])};case 2:return d?function(_){return this.fromWireType(We[_>>1])}:function(_){return this.fromWireType(Ce[_>>1])};case 4:return d?function(_){return this.fromWireType(de[_>>2])}:function(_){return this.fromWireType(Pe[_>>2])};default:throw new TypeError(`invalid integer width (${a}): ${o}`)}},Gg=(o,a,d,_)=>{a=Xt(a);function S(){}S.values={},Wn(o,{name:a,constructor:S,fromWireType:function(E){return this.constructor.values[E]},toWireType:(E,D)=>D.value,argPackAdvance:vi,readValueFromPointer:Hg(a,d,_),destructorFunction:null}),Kl(a,S)},so=(o,a)=>{var d=Fr[o];return d===void 0&&xt(`${a} has unknown type ${Rf(o)}`),d},Wg=(o,a,d)=>{var _=so(o,"enum");a=Xt(a);var S=_.constructor,E=Object.create(_.constructor.prototype,{value:{value:d},constructor:{value:xa(`${_.name}_${a}`,function(){})}});S.values[d]=E,S[a]=E},Xg=(o,a)=>{switch(a){case 4:return function(d){return this.fromWireType(X[d>>2])};case 8:return function(d){return this.fromWireType(st[d>>3])};default:throw new TypeError(`invalid float width (${a}): ${o}`)}},qg=(o,a,d)=>{a=Xt(a),Wn(o,{name:a,fromWireType:_=>_,toWireType:(_,S)=>{if(typeof S!="number"&&typeof S!="boolean")throw new TypeError(`Cannot convert ${Lr(S)} to ${this.name}`);return S},argPackAdvance:vi,readValueFromPointer:Xg(a,d),destructorFunction:null})},$g=(o,a,d,_,S,E,D,L)=>{var z=Ta(a,d);o=Xt(o),o=eh(o),S=yi(_,S,D),Kl(o,function(){Ur(`Cannot call ${o} due to unbound types`,z)},a-1),Qn([],z,J=>{var ne=[J[0],null].concat(J.slice(1));return Af(o,Ea(o,ne,null,S,E,D),a-1),[]})},Yg=(o,a,d,_,S)=>{a=Xt(a);let E=_===0,D=z=>z;if(E){var L=32-8*d;D=z=>z<<L>>>L,S=D(S)}Wn(o,{name:a,fromWireType:D,toWireType:(z,J)=>{if(typeof J!="number"&&typeof J!="boolean")throw new TypeError(`Cannot convert "${Lr(J)}" to ${a}`);return xf(a,J,_,S),J},argPackAdvance:vi,readValueFromPointer:yf(a,d,_!==0),destructorFunction:null})},Zg=(o,a,d)=>{var _=[Int8Array,Uint8Array,Int16Array,Uint16Array,Int32Array,Uint32Array,Float32Array,Float64Array,BigInt64Array,BigUint64Array],S=_[a];function E(D){var L=Pe[D>>2],z=Pe[D+4>>2];return new S(ce.buffer,z,L)}d=Xt(d),Wn(o,{name:d,fromWireType:E,argPackAdvance:vi,readValueFromPointer:E},{ignoreDuplicateRegistrations:!0})},Jg=Object.assign({optional:!0},Ff),jg=(o,a)=>{Wn(o,Jg)},Nr=(o,a,d)=>(F(typeof d=="number","stringToUTF8(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),tt(o,be,a,d)),Kg=(o,a)=>{a=Xt(a);var d=!0;Wn(o,{name:a,fromWireType(_){var S=Pe[_>>2],E=_+4,D;if(d)for(var L=E,z=0;z<=S;++z){var J=E+z;if(z==S||be[J]==0){var ne=J-L,he=Hn(L,ne);D===void 0?D=he:(D+="\0",D+=he),L=J+1}}else{for(var pe=new Array(S),z=0;z<S;++z)pe[z]=String.fromCharCode(be[E+z]);D=pe.join("")}return ei(_),D},toWireType(_,S){S instanceof ArrayBuffer&&(S=new Uint8Array(S));var E,D=typeof S=="string";D||ArrayBuffer.isView(S)&&S.BYTES_PER_ELEMENT==1||xt("Cannot pass non-string to std::string"),d&&D?E=Ne(S):E=S.length;var L=sh(4+E+1),z=L+4;if(Pe[L>>2]=E,D)if(d)Nr(S,z,E+1);else for(var J=0;J<E;++J){var ne=S.charCodeAt(J);ne>255&&(ei(L),xt("String has UTF-16 code units that do not fit in 8 bits")),be[z+J]=ne}else be.set(S,z);return _!==null&&_.push(ei,L),L},argPackAdvance:vi,readValueFromPointer:ba,destructorFunction(_){ei(_)}})},Uf=typeof TextDecoder<"u"?new TextDecoder("utf-16le"):void 0,Qg=(o,a)=>{F(o%2==0,"Pointer passed to UTF16ToString must be aligned to two bytes!");for(var d=o>>1,_=d+a/2,S=d;!(S>=_)&&Ce[S];)++S;if(S-d>16&&Uf)return Uf.decode(Ce.subarray(d,S));for(var E="",D=d;!(D>=_);++D){var L=Ce[D];if(L==0)break;E+=String.fromCharCode(L)}return E},e0=(o,a,d)=>{if(F(a%2==0,"Pointer passed to stringToUTF16 must be aligned to two bytes!"),F(typeof d=="number","stringToUTF16(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),d??=2147483647,d<2)return 0;d-=2;for(var _=a,S=d<o.length*2?d/2:o.length,E=0;E<S;++E){var D=o.charCodeAt(E);We[a>>1]=D,a+=2}return We[a>>1]=0,a-_},t0=o=>o.length*2,n0=(o,a)=>{F(o%4==0,"Pointer passed to UTF32ToString must be aligned to four bytes!");for(var d="",_=0;!(_>=a/4);_++){var S=de[o+_*4>>2];if(!S)break;d+=String.fromCodePoint(S)}return d},i0=(o,a,d)=>{if(F(a%4==0,"Pointer passed to stringToUTF32 must be aligned to four bytes!"),F(typeof d=="number","stringToUTF32(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),d??=2147483647,d<4)return 0;for(var _=a,S=_+d-4,E=0;E<o.length;++E){var D=o.codePointAt(E);if(D>65535&&E++,de[a>>2]=D,a+=4,a+4>S)break}return de[a>>2]=0,a-_},r0=o=>{for(var a=0,d=0;d<o.length;++d){var _=o.codePointAt(d);_>65535&&d++,a+=4}return a},s0=(o,a,d)=>{d=Xt(d);var _,S,E,D;a===2?(_=Qg,S=e0,D=t0,E=L=>Ce[L>>1]):a===4&&(_=n0,S=i0,D=r0,E=L=>Pe[L>>2]),Wn(o,{name:d,fromWireType:L=>{for(var z=Pe[L>>2],J,ne=L+4,he=0;he<=z;++he){var pe=L+4+he*a;if(he==z||E(pe)==0){var fe=pe-ne,ve=_(ne,fe);J===void 0?J=ve:(J+="\0",J+=ve),ne=pe+a}}return ei(L),J},toWireType:(L,z)=>{typeof z!="string"&&xt(`Cannot pass non-string to C++ string type ${d}`);var J=D(z),ne=sh(4+J+a);return Pe[ne>>2]=J/a,S(z,ne+4,J+a),L!==null&&L.push(ei,ne),ne},argPackAdvance:vi,readValueFromPointer:ba,destructorFunction(L){ei(L)}})},o0=(o,a)=>{Lf(o)},a0=(o,a)=>{a=Xt(a),Wn(o,{isVoid:!0,name:a,argPackAdvance:0,fromWireType:()=>{},toWireType:(d,_)=>{}})},c0=()=>{throw new H},Nf=(o,a,d)=>{var _=[],S=o.toWireType(_,d);return _.length&&(Pe[a>>2]=Ht.toHandle(_)),S},l0=(o,a,d)=>(o=Ht.toValue(o),a=so(a,"emval::as"),Nf(a,d,o)),h0=(o,a)=>(o=Ht.toValue(o),a=so(a,"emval::as"),a.toWireType(null,o)),Aa=[],u0=(o,a,d,_)=>(o=Aa[o],a=Ht.toValue(a),o(null,a,d,_)),f0={},nh=o=>{var a=f0[o];return a===void 0?Xt(o):a},d0=(o,a,d,_,S)=>(o=Aa[o],a=Ht.toValue(a),d=nh(d),o(a,a[d],_,S)),Of=()=>globalThis,p0=o=>o===0?Ht.toHandle(Of()):(o=nh(o),Ht.toHandle(Of()[o])),m0=o=>{var a=Aa.length;return Aa.push(o),a},g0=(o,a)=>{for(var d=new Array(o),_=0;_<o;++_)d[_]=so(Pe[a+_*4>>2],`parameter ${_}`);return d},_0=(o,a,d)=>{var _=g0(o,a),S=_.shift();o--;var E=`return function (obj, func, destructorsRef, args) {
`,D=0,L=[];d===0&&L.push("obj");for(var z=["retType"],J=[S],ne=0;ne<o;++ne)L.push(`arg${ne}`),z.push(`argType${ne}`),J.push(_[ne]),E+=`  var arg${ne} = argType${ne}.readValueFromPointer(args${D?"+"+D:""});
`,D+=_[ne].argPackAdvance;var he=d===1?"new func":"func.call";E+=`  var rv = ${he}(${L.join(", ")});
`,S.isVoid||(z.push("emval_returnValue"),J.push(Nf),E+=`  return emval_returnValue(retType, destructorsRef, rv);
`),E+=`};
`;var pe=new Function(...z,E)(...J),fe=`methodCaller<(${_.map(ve=>ve.name).join(", ")}) => ${S.name}>`;return m0(xa(fe,pe))},v0=(o,a)=>(o=Ht.toValue(o),a=Ht.toValue(a),Ht.toHandle(o[a])),y0=o=>{o>9&&(xi[o+1]+=1)},x0=o=>(o=Ht.toValue(o),typeof o=="number"),S0=o=>(o=Ht.toValue(o),typeof o=="string"),b0=()=>Ht.toHandle([]),M0=o=>Ht.toHandle(nh(o)),w0=o=>{var a=Ht.toValue(o);Ql(a),th(o)},E0=(o,a)=>{o=so(o,"_emval_take_value");var d=o.readValueFromPointer(a);return Ht.toHandle(d)},T0=o=>{throw o=Ht.toValue(o),o},A0=o=>o%4===0&&(o%100!==0||o%400===0),C0=[0,31,60,91,121,152,182,213,244,274,305,335],R0=[0,31,59,90,120,151,181,212,243,273,304,334],kf=o=>{var a=A0(o.getFullYear()),d=a?C0:R0,_=d[o.getMonth()]+o.getDate()-1;return _},P0=9007199254740992,I0=-9007199254740992,ih=o=>o<I0||o>P0?NaN:Number(o);function D0(o,a){o=ih(o);var d=new Date(o*1e3);de[a>>2]=d.getSeconds(),de[a+4>>2]=d.getMinutes(),de[a+8>>2]=d.getHours(),de[a+12>>2]=d.getDate(),de[a+16>>2]=d.getMonth(),de[a+20>>2]=d.getFullYear()-1900,de[a+24>>2]=d.getDay();var _=kf(d)|0;de[a+28>>2]=_,de[a+36>>2]=-(d.getTimezoneOffset()*60);var S=new Date(d.getFullYear(),0,1),E=new Date(d.getFullYear(),6,1).getTimezoneOffset(),D=S.getTimezoneOffset(),L=(E!=D&&d.getTimezoneOffset()==Math.min(D,E))|0;de[a+32>>2]=L}var F0=function(o){var a=(()=>{var d=new Date(de[o+20>>2]+1900,de[o+16>>2],de[o+12>>2],de[o+8>>2],de[o+4>>2],de[o>>2],0),_=de[o+32>>2],S=d.getTimezoneOffset(),E=new Date(d.getFullYear(),0,1),D=new Date(d.getFullYear(),6,1).getTimezoneOffset(),L=E.getTimezoneOffset(),z=Math.min(L,D);if(_<0)de[o+32>>2]=+(D!=L&&z==S);else if(_>0!=(z==S)){var J=Math.max(L,D),ne=_>0?z:J;d.setTime(d.getTime()+(ne-S)*6e4)}de[o+24>>2]=d.getDay();var he=kf(d)|0;de[o+28>>2]=he,de[o>>2]=d.getSeconds(),de[o+4>>2]=d.getMinutes(),de[o+8>>2]=d.getHours(),de[o+12>>2]=d.getDate(),de[o+16>>2]=d.getMonth(),de[o+20>>2]=d.getYear();var pe=d.getTime();return isNaN(pe)?-1:pe/1e3})();return BigInt(a)},L0=(o,a,d,_)=>{var S=new Date().getFullYear(),E=new Date(S,0,1),D=new Date(S,6,1),L=E.getTimezoneOffset(),z=D.getTimezoneOffset(),J=Math.max(L,z);Pe[o>>2]=J*60,de[a>>2]=+(L!=z);var ne=fe=>{var ve=fe>=0?"-":"+",Qe=Math.abs(fe),yt=String(Math.floor(Qe/60)).padStart(2,"0"),gt=String(Qe%60).padStart(2,"0");return`UTC${ve}${yt}${gt}`},he=ne(L),pe=ne(z);F(he),F(pe),F(Ne(he)<=16,`timezone name truncated to fit in TZNAME_MAX (${he})`),F(Ne(pe)<=16,`timezone name truncated to fit in TZNAME_MAX (${pe})`),z<L?(Nr(he,d,17),Nr(pe,_,17)):(Nr(he,_,17),Nr(pe,d,17))},Bf=()=>performance.now(),zf=()=>Date.now(),U0=1,N0=o=>o>=0&&o<=3;function O0(o,a,d){if(a=ih(a),!N0(o))return 28;var _;if(o===0)_=zf();else if(U0)_=Bf();else return 52;var S=Math.round(_*1e3*1e3);return He[d>>3]=BigInt(S),0}var Ca=[],k0=(o,a)=>{F(Array.isArray(Ca)),F(a%16==0),Ca.length=0;for(var d;d=be[o++];){var _=String.fromCharCode(d),S=["d","f","i","p"];S.push("j"),F(S.includes(_),`Invalid character ${d}("${_}") in readEmAsmArgs! Use only [${S}], and do not specify "v" for void return argument.`);var E=d!=105;E&=d!=112,a+=E&&a%8?4:0,Ca.push(d==112?Pe[a>>2]:d==106?He[a>>3]:d==105?de[a>>2]:st[a>>3]),a+=E?8:4}return Ca},B0=(o,a,d)=>{var _=k0(a,d);return F(qf.hasOwnProperty(o),`No EM_ASM constant found at address ${o}.  The loaded WebAssembly file is likely out of sync with the generated JavaScript.`),qf[o](..._)},z0=(o,a,d)=>B0(o,a,d),Vf=()=>2147483648,V0=()=>Vf(),H0=(o,a)=>(F(a,"alignment argument is required"),Math.ceil(o/a)*a),G0=o=>{var a=le.buffer,d=(o-a.byteLength+65535)/65536|0;try{return le.grow(d),Ct(),1}catch(_){M(`growMemory: Attempted to grow heap from ${a.byteLength} bytes to ${o} bytes, but got error: ${_}`)}},W0=o=>{var a=be.length;o>>>=0,F(o>a);var d=Vf();if(o>d)return M(`Cannot enlarge memory, requested ${o} bytes, but the limit is ${d} bytes!`),!1;for(var _=1;_<=4;_*=2){var S=a*(1+.2/_);S=Math.min(S,o+100663296);var E=Math.min(d,H0(Math.max(o,S),65536)),D=G0(E);if(D)return!0}return M(`Failed to grow the heap from ${a} bytes to ${E} bytes, not enough memory!`),!1},rh={},X0=()=>h||"./this.program",oo=()=>{if(!oo.strings){var o=(typeof navigator=="object"&&navigator.language||"C").replace("-","_")+".UTF-8",a={USER:"web_user",LOGNAME:"web_user",PATH:"/",PWD:"/",HOME:"/home/web_user",LANG:o,_:X0()};for(var d in rh)rh[d]===void 0?delete a[d]:a[d]=rh[d];var _=[];for(var d in a)_.push(`${d}=${a[d]}`);oo.strings=_}return oo.strings},q0=(o,a)=>{var d=0,_=0;for(var S of oo()){var E=a+d;Pe[o+_>>2]=E,d+=Nr(S,E,1/0)+1,_+=4}return 0},$0=(o,a)=>{var d=oo();Pe[o>>2]=d.length;var _=0;for(var S of d)_+=Ne(S)+1;return Pe[a>>2]=_,0},Hf=0,Gf=()=>_e||Hf>0,Y0=o=>{O=o,Gf()||(t.onExit?.(o),C=!0),p(o,new ct(o))},Z0=(o,a)=>{if(O=o,fy(),Gf()&&!a){var d=`program exited (with status: ${o}), but keepRuntimeAlive() is set (counter=${Hf}) due to an async operation, so halting execution but not exiting the runtime or preventing further async execution (you can use emscripten_force_exit, if you want to force a true shutdown)`;rt?.(d),M(d)}Y0(o)},J0=Z0;function j0(o){try{var a=vt.getStreamFromFD(o);return I.close(a),0}catch(d){if(typeof I>"u"||d.name!=="ErrnoError")throw d;return d.errno}}var K0=(o,a,d,_)=>{for(var S=0,E=0;E<d;E++){var D=Pe[a>>2],L=Pe[a+4>>2];a+=8;var z=I.read(o,ce,D,L,_);if(z<0)return-1;if(S+=z,z<L)break;typeof _<"u"&&(_+=z)}return S};function Q0(o,a,d,_){try{var S=vt.getStreamFromFD(o),E=K0(S,a,d);return Pe[_>>2]=E,0}catch(D){if(typeof I>"u"||D.name!=="ErrnoError")throw D;return D.errno}}function e_(o,a,d,_){a=ih(a);try{if(isNaN(a))return 61;var S=vt.getStreamFromFD(o);return I.llseek(S,a,d),He[_>>3]=BigInt(S.position),S.getdents&&a===0&&d===0&&(S.getdents=null),0}catch(E){if(typeof I>"u"||E.name!=="ErrnoError")throw E;return E.errno}}var t_=(o,a,d,_)=>{for(var S=0,E=0;E<d;E++){var D=Pe[a>>2],L=Pe[a+4>>2];a+=8;var z=I.write(o,ce,D,L,_);if(z<0)return-1;if(S+=z,z<L)break;typeof _<"u"&&(_+=z)}return S};function n_(o,a,d,_){try{var S=vt.getStreamFromFD(o),E=t_(S,a,d);return Pe[_>>2]=E,0}catch(D){if(typeof I>"u"||D.name!=="ErrnoError")throw D;return D.errno}}var i_=o=>o,r_=o=>{var a=t["_"+o];return F(a,"Cannot call unknown function "+o+", make sure it is exported"),a},s_=(o,a)=>{F(o.length>=0,"writeArrayToMemory array must have a length (should be an array or typed array)"),ce.set(o,a)},Ra=o=>Kf(o),o_=o=>{var a=Ne(o)+1,d=Ra(a);return Nr(o,d,a),d},Wf=(o,a,d,_,S)=>{var E={string:ve=>{var Qe=0;return ve!=null&&ve!==0&&(Qe=o_(ve)),Qe},array:ve=>{var Qe=Ra(ve.length);return s_(ve,Qe),Qe}};function D(ve){return a==="string"?Hn(ve):a==="boolean"?!!ve:ve}var L=r_(o),z=[],J=0;if(F(a!=="array",'Return type should not be "array".'),_)for(var ne=0;ne<_.length;ne++){var he=E[d[ne]];he?(J===0&&(J=ue()),z[ne]=he(_[ne])):z[ne]=_[ne]}var pe=L(...z);function fe(ve){return J!==0&&se(J),D(ve)}return pe=fe(pe),pe},a_=(o,a,d,_)=>(...S)=>Wf(o,a,d,S,_),c_=(...o)=>I.createPath(...o),l_=(...o)=>I.unlink(...o),h_=(...o)=>I.createLazyFile(...o),u_=(...o)=>I.createDevice(...o),f_=o=>Pa(o),d_=o=>ch(o),p_=o=>{var a=ue(),d=Ra(4),_=Ra(4);ed(o,d,_);var S=Pe[d>>2],E=Pe[_>>2],D=Hn(S);ei(S);var L;return E&&(L=Hn(E),ei(E)),se(a),[D,L]},Xf=o=>p_(o);I.createPreloadedFile=ln,I.staticInit(),Mg(),Ig(),F(xi.length===10),t.noExitRuntime&&(_e=t.noExitRuntime),t.preloadPlugins&&(Lt=t.preloadPlugins),t.print&&(w=t.print),t.printErr&&(M=t.printErr),t.wasmBinary&&(R=t.wasmBinary),__(),t.arguments&&(u=t.arguments),t.thisProgram&&(h=t.thisProgram),F(typeof t.memoryInitializerPrefixURL>"u","Module.memoryInitializerPrefixURL option was removed, use Module.locateFile instead"),F(typeof t.pthreadMainPrefixURL>"u","Module.pthreadMainPrefixURL option was removed, use Module.locateFile instead"),F(typeof t.cdInitializerPrefixURL>"u","Module.cdInitializerPrefixURL option was removed, use Module.locateFile instead"),F(typeof t.filePackagePrefixURL>"u","Module.filePackagePrefixURL option was removed, use Module.locateFile instead"),F(typeof t.read>"u","Module.read option was removed"),F(typeof t.readAsync>"u","Module.readAsync option was removed (modify readAsync in JS)"),F(typeof t.readBinary>"u","Module.readBinary option was removed (modify readBinary in JS)"),F(typeof t.setWindowTitle>"u","Module.setWindowTitle option was removed (modify emscripten_set_window_title in JS)"),F(typeof t.TOTAL_MEMORY>"u","Module.TOTAL_MEMORY has been renamed Module.INITIAL_MEMORY"),F(typeof t.ENVIRONMENT>"u","Module.ENVIRONMENT has been deprecated. To force the environment, use the ENVIRONMENT compile-time option (for example, -sENVIRONMENT=web or -sENVIRONMENT=node)"),F(typeof t.STACK_SIZE>"u","STACK_SIZE can no longer be set at runtime.  Use -sSTACK_SIZE at link time"),F(typeof t.wasmMemory>"u","Use of `wasmMemory` detected.  Use -sIMPORTED_MEMORY to define wasmMemory externally"),F(typeof t.INITIAL_MEMORY>"u","Detected runtime INITIAL_MEMORY setting.  Use -sIMPORTED_MEMORY to define wasmMemory dynamically"),t.addRunDependency=me,t.removeRunDependency=ye,t.ccall=Wf,t.cwrap=a_,t.FS_createPreloadedFile=ln,t.FS_unlink=l_,t.FS_createPath=c_,t.FS_createDevice=u_,t.FS=I,t.FS_createDataFile=At,t.FS_createLazyFile=h_,t.MEMFS=Xe;var m_=["writeI53ToI64","writeI53ToI64Clamped","writeI53ToI64Signaling","writeI53ToU64Clamped","writeI53ToU64Signaling","readI53FromI64","readI53FromU64","convertI32PairToI53","convertI32PairToI53Checked","convertU32PairToI53","getTempRet0","zeroMemory","withStackSave","inetPton4","inetNtop4","inetPton6","inetNtop6","readSockaddr","writeSockaddr","emscriptenLog","runMainThreadEmAsm","jstoi_q","autoResumeAudioContext","getDynCaller","dynCall","handleException","runtimeKeepalivePush","runtimeKeepalivePop","callUserCallback","maybeExit","asmjsMangle","HandleAllocator","getNativeTypeSize","addOnInit","addOnPostCtor","addOnPreMain","addOnExit","STACK_SIZE","STACK_ALIGN","POINTER_SIZE","ASSERTIONS","uleb128Encode","sigToWasmTypes","generateFuncType","convertJsFunctionToWasm","getEmptyTableSlot","updateTableMap","getFunctionAddress","addFunction","removeFunction","reallyNegative","unSign","strLen","reSign","formatString","intArrayToString","stringToAscii","stringToNewUTF8","registerKeyEventCallback","maybeCStringToJsString","findEventTarget","getBoundingClientRect","fillMouseEventData","registerMouseEventCallback","registerWheelEventCallback","registerUiEventCallback","registerFocusEventCallback","fillDeviceOrientationEventData","registerDeviceOrientationEventCallback","fillDeviceMotionEventData","registerDeviceMotionEventCallback","screenOrientation","fillOrientationChangeEventData","registerOrientationChangeEventCallback","fillFullscreenChangeEventData","registerFullscreenChangeEventCallback","JSEvents_requestFullscreen","JSEvents_resizeCanvasForFullscreen","registerRestoreOldStyle","hideEverythingExceptGivenElement","restoreHiddenElements","setLetterbox","softFullscreenResizeWebGLRenderTarget","doRequestFullscreen","fillPointerlockChangeEventData","registerPointerlockChangeEventCallback","registerPointerlockErrorEventCallback","requestPointerLock","fillVisibilityChangeEventData","registerVisibilityChangeEventCallback","registerTouchEventCallback","fillGamepadEventData","registerGamepadEventCallback","registerBeforeUnloadEventCallback","fillBatteryEventData","battery","registerBatteryEventCallback","setCanvasElementSize","getCanvasElementSize","jsStackTrace","getCallstack","convertPCtoSourceLocation","wasiRightsToMuslOFlags","wasiOFlagsToMuslOFlags","safeSetTimeout","setImmediateWrapped","safeRequestAnimationFrame","clearImmediateWrapped","registerPostMainLoop","registerPreMainLoop","getPromise","makePromise","idsToPromises","makePromiseCallback","Browser_asyncPrepareDataCounter","arraySum","addDays","getSocketFromFD","getSocketAddress","FS_mkdirTree","_setNetworkCallback","heapObjectForWebGLType","toTypedArrayIndex","webgl_enable_ANGLE_instanced_arrays","webgl_enable_OES_vertex_array_object","webgl_enable_WEBGL_draw_buffers","webgl_enable_WEBGL_multi_draw","webgl_enable_EXT_polygon_offset_clamp","webgl_enable_EXT_clip_control","webgl_enable_WEBGL_polygon_mode","emscriptenWebGLGet","computeUnpackAlignedImageSize","colorChannelsInGlTextureFormat","emscriptenWebGLGetTexPixelData","emscriptenWebGLGetUniform","webglGetUniformLocation","webglPrepareUniformLocationsBeforeFirstUse","webglGetLeftBracePos","emscriptenWebGLGetVertexAttrib","__glGetActiveAttribOrUniform","writeGLArray","registerWebGlEventCallback","runAndAbortIfError","ALLOC_NORMAL","ALLOC_STACK","allocate","writeStringToMemory","writeAsciiToMemory","demangle","stackTrace","getFunctionArgsName","createJsInvokerSignature","PureVirtualError","registerInheritedInstance","unregisterInheritedInstance","getInheritedInstanceCount","getLiveInheritedInstances","setDelayFunction","count_emval_handles"];m_.forEach(De);var g_=["run","out","err","callMain","abort","wasmMemory","wasmExports","HEAPF32","HEAPF64","HEAP8","HEAPU8","HEAP16","HEAPU16","HEAP32","HEAPU32","HEAP64","HEAPU64","writeStackCookie","checkStackCookie","INT53_MAX","INT53_MIN","bigintToI53Checked","stackSave","stackRestore","stackAlloc","setTempRet0","ptrToString","exitJS","getHeapMax","growMemory","ENV","ERRNO_CODES","strError","DNS","Protocols","Sockets","timers","warnOnce","readEmAsmArgsArray","readEmAsmArgs","runEmAsmFunction","getExecutableName","keepRuntimeAlive","asyncLoad","alignMemory","mmapAlloc","wasmTable","getUniqueRunDependency","noExitRuntime","addOnPreRun","addOnPostRun","freeTableIndexes","functionsInTableMap","setValue","getValue","PATH","PATH_FS","UTF8Decoder","UTF8ArrayToString","UTF8ToString","stringToUTF8Array","stringToUTF8","lengthBytesUTF8","intArrayFromString","AsciiToString","UTF16Decoder","UTF16ToString","stringToUTF16","lengthBytesUTF16","UTF32ToString","stringToUTF32","lengthBytesUTF32","stringToUTF8OnStack","writeArrayToMemory","JSEvents","specialHTMLTargets","findCanvasEventTarget","currentFullscreenStrategy","restoreOldWindowedStyle","UNWIND_CACHE","ExitStatus","getEnvStrings","checkWasiClock","doReadv","doWritev","initRandomFill","randomFill","emSetImmediate","emClearImmediate_deps","emClearImmediate","promiseMap","uncaughtExceptionCount","exceptionLast","exceptionCaught","ExceptionInfo","findMatchingCatch","getExceptionMessageCommon","Browser","requestFullscreen","requestFullScreen","setCanvasSize","getUserMedia","createContext","getPreloadedImageData__data","wget","MONTH_DAYS_REGULAR","MONTH_DAYS_LEAP","MONTH_DAYS_REGULAR_CUMULATIVE","MONTH_DAYS_LEAP_CUMULATIVE","isLeapYear","ydayFromDate","SYSCALLS","preloadPlugins","FS_modeStringToFlags","FS_getMode","FS_stdin_getChar_buffer","FS_stdin_getChar","FS_readFile","FS_root","FS_mounts","FS_devices","FS_streams","FS_nextInode","FS_nameTable","FS_currentPath","FS_initialized","FS_ignorePermissions","FS_filesystems","FS_syncFSRequests","FS_readFiles","FS_lookupPath","FS_getPath","FS_hashName","FS_hashAddNode","FS_hashRemoveNode","FS_lookupNode","FS_createNode","FS_destroyNode","FS_isRoot","FS_isMountpoint","FS_isFile","FS_isDir","FS_isLink","FS_isChrdev","FS_isBlkdev","FS_isFIFO","FS_isSocket","FS_flagsToPermissionString","FS_nodePermissions","FS_mayLookup","FS_mayCreate","FS_mayDelete","FS_mayOpen","FS_checkOpExists","FS_nextfd","FS_getStreamChecked","FS_getStream","FS_createStream","FS_closeStream","FS_dupStream","FS_doSetAttr","FS_chrdev_stream_ops","FS_major","FS_minor","FS_makedev","FS_registerDevice","FS_getDevice","FS_getMounts","FS_syncfs","FS_mount","FS_unmount","FS_lookup","FS_mknod","FS_statfs","FS_statfsStream","FS_statfsNode","FS_create","FS_mkdir","FS_mkdev","FS_symlink","FS_rename","FS_rmdir","FS_readdir","FS_readlink","FS_stat","FS_fstat","FS_lstat","FS_doChmod","FS_chmod","FS_lchmod","FS_fchmod","FS_doChown","FS_chown","FS_lchown","FS_fchown","FS_doTruncate","FS_truncate","FS_ftruncate","FS_utime","FS_open","FS_close","FS_isClosed","FS_llseek","FS_read","FS_write","FS_mmap","FS_msync","FS_ioctl","FS_writeFile","FS_cwd","FS_chdir","FS_createDefaultDirectories","FS_createDefaultDevices","FS_createSpecialDirectories","FS_createStandardStreams","FS_staticInit","FS_init","FS_quit","FS_findObject","FS_analyzePath","FS_createFile","FS_forceLoadFile","FS_absolutePath","FS_createFolder","FS_createLink","FS_joinPath","FS_mmapAlloc","FS_standardizePath","TTY","PIPEFS","SOCKFS","tempFixedLengthArray","miniTempWebGLFloatBuffers","miniTempWebGLIntBuffers","GL","AL","GLUT","EGL","GLEW","IDBStore","SDL","SDL_gfx","allocateUTF8","allocateUTF8OnStack","print","printErr","jstoi_s","InternalError","BindingError","throwInternalError","throwBindingError","registeredTypes","awaitingDependencies","typeDependencies","tupleRegistrations","structRegistrations","sharedRegisterType","whenDependentTypesAreResolved","getTypeName","getFunctionName","heap32VectorToArray","requireRegisteredType","usesDestructorStack","checkArgCount","getRequiredArgCount","createJsInvoker","UnboundTypeError","GenericWireTypeSize","EmValType","EmValOptionalType","throwUnboundTypeError","ensureOverloadTable","exposePublicSymbol","replacePublicSymbol","createNamedFunction","embindRepr","registeredInstances","getBasestPointer","getInheritedInstance","registeredPointers","registerType","integerReadValueFromPointer","enumReadValueFromPointer","floatReadValueFromPointer","assertIntegerRange","readPointer","runDestructors","craftInvokerFunction","embind__requireFunction","genericPointerToWireType","constNoSmartPtrRawPointerToWireType","nonConstNoSmartPtrRawPointerToWireType","init_RegisteredPointer","RegisteredPointer","RegisteredPointer_fromWireType","runDestructor","releaseClassHandle","finalizationRegistry","detachFinalizer_deps","detachFinalizer","attachFinalizer","makeClassHandle","init_ClassHandle","ClassHandle","throwInstanceAlreadyDeleted","deletionQueue","flushPendingDeletes","delayFunction","RegisteredClass","shallowCopyInternalPointer","downcastPointer","upcastPointer","validateThis","char_0","char_9","makeLegalFunctionName","emval_freelist","emval_handles","emval_symbols","getStringOrSymbol","Emval","emval_get_global","emval_returnValue","emval_lookupTypes","emval_methodCallers","emval_addMethodCaller"];g_.forEach($e),t.incrementExceptionRefcount=f_,t.decrementExceptionRefcount=d_,t.getExceptionMessage=Xf;function __(){G("fetchSettings")}var qf={707192:()=>{typeof t<"u"&&"mjDISABLESTRING mjENABLESTRING mjFRAMESTRING mjLABELSTRING mjRNDSTRING mjTIMERSTRING mjVISSTRING".split(" ").forEach(function(o){Object.defineProperty(t,o,{get:function(){return t["get_"+o]()},set:function(a){},enumerable:!0,configurable:!0})})}},$f=$("___getTypeName"),sh=$("_malloc"),v_=$("___cxa_free_exception"),oh=$("_fflush"),ei=$("_free"),ah=$("_emscripten_stack_get_end"),y_=$("_emscripten_stack_get_base"),Yf=$("_strerror"),xe=$("_setThrew"),Zf=$("__emscripten_tempret_set"),Jf=$("_emscripten_stack_init"),x_=$("_emscripten_stack_get_free"),jf=$("__emscripten_stack_restore"),Kf=$("__emscripten_stack_alloc"),Qf=$("_emscripten_stack_get_current"),ch=$("___cxa_decrement_exception_refcount"),Pa=$("___cxa_increment_exception_refcount"),ed=$("___get_exception_message"),td=$("___cxa_can_catch"),nd=$("___cxa_get_exception_ptr");function S_(o){$f=Oe("__getTypeName",1),sh=Oe("malloc",1),v_=Oe("__cxa_free_exception",1),oh=Oe("fflush",1),ei=Oe("free",1),ah=o.emscripten_stack_get_end,y_=o.emscripten_stack_get_base,Yf=Oe("strerror",1),xe=Oe("setThrew",2),Zf=Oe("_emscripten_tempret_set",1),Jf=o.emscripten_stack_init,x_=o.emscripten_stack_get_free,jf=o._emscripten_stack_restore,Kf=o._emscripten_stack_alloc,Qf=o.emscripten_stack_get_current,ch=Oe("__cxa_decrement_exception_refcount",1),Pa=Oe("__cxa_increment_exception_refcount",1),ed=Oe("__get_exception_message",3),td=Oe("__cxa_can_catch",3),nd=Oe("__cxa_get_exception_ptr",1)}var id={__assert_fail:Vi,__cxa_begin_catch:da,__cxa_current_primary_exception:os,__cxa_end_catch:as,__cxa_find_matching_catch_2:Xl,__cxa_find_matching_catch_3:ql,__cxa_find_matching_catch_4:$l,__cxa_rethrow:pa,__cxa_rethrow_primary_exception:Yl,__cxa_throw:k,__cxa_uncaught_exceptions:Q,__resumeException:ae,__syscall_dup3:tn,__syscall_fcntl64:Hi,__syscall_fstat64:og,__syscall_ioctl:ag,__syscall_lstat64:cg,__syscall_newfstatat:lg,__syscall_openat:hg,__syscall_stat64:ug,_abort_js:fg,_embind_register_bigint:pg,_embind_register_bool:mg,_embind_register_class:Fg,_embind_register_class_class_function:Og,_embind_register_class_constructor:kg,_embind_register_class_function:Bg,_embind_register_class_property:zg,_embind_register_constant:Vg,_embind_register_emval:Lf,_embind_register_enum:Gg,_embind_register_enum_value:Wg,_embind_register_float:qg,_embind_register_function:$g,_embind_register_integer:Yg,_embind_register_memory_view:Zg,_embind_register_optional:jg,_embind_register_std_string:Kg,_embind_register_std_wstring:s0,_embind_register_user_type:o0,_embind_register_void:a0,_emscripten_throw_longjmp:c0,_emval_as:l0,_emval_as_int64:h0,_emval_call:u0,_emval_call_method:d0,_emval_decref:th,_emval_get_global:p0,_emval_get_method_caller:_0,_emval_get_property:v0,_emval_incref:y0,_emval_is_number:x0,_emval_is_string:S0,_emval_new_array:b0,_emval_new_cstring:M0,_emval_run_destructors:w0,_emval_take_value:E0,_emval_throw:T0,_localtime_js:D0,_mktime_js:F0,_tzset_js:L0,clock_time_get:O0,emscripten_asm_const_int:z0,emscripten_date_now:zf,emscripten_get_heap_max:V0,emscripten_get_now:Bf,emscripten_resize_heap:W0,environ_get:q0,environ_sizes_get:$0,exit:J0,fd_close:j0,fd_read:Q0,fd_seek:e_,fd_write:n_,invoke_ddd:ey,invoke_dddi:fv,invoke_dddidi:dv,invoke_ddidi:uv,invoke_di:pv,invoke_didd:Gv,invoke_dii:nv,invoke_diii:N_,invoke_diiii:hv,invoke_diiiidd:cv,invoke_diiiidi:B_,invoke_diiiii:P_,invoke_diiiiii:X_,invoke_diiiiiii:mv,invoke_diiiiiiiii:G_,invoke_diiiiiiiiiiii:W_,invoke_fiii:cy,invoke_i:I_,invoke_id:Cv,invoke_ii:w_,invoke_iid:Ev,invoke_iidiii:Q_,invoke_iidiiid:j_,invoke_iidiiiiidi:ev,invoke_iii:b_,invoke_iiid:tv,invoke_iiididdddddd:K_,invoke_iiidiiiiiiii:J_,invoke_iiii:A_,invoke_iiiidddiiiii:_v,invoke_iiiii:U_,invoke_iiiiid:zv,invoke_iiiiii:Fv,invoke_iiiiiii:Av,invoke_iiiiiiii:wv,invoke_iiiiiiiidd:Vv,invoke_iiiiiiiii:av,invoke_iiiiiiiiid:Qv,invoke_iiiiiiiiii:Iv,invoke_iiiiiiiiiidddiiiiiiiii:Z_,invoke_iiiiiiiiiii:Rv,invoke_iiiiiiiiiiii:ly,invoke_iiiiiiiiiiiii:ay,invoke_iiiiiiiiiiiiii:qv,invoke_iiij:Dv,invoke_iiji:Pv,invoke_j:sy,invoke_ji:jv,invoke_jiiii:Lv,invoke_jij:$v,invoke_v:T_,invoke_vi:E_,invoke_vid:Tv,invoke_viddd:Uv,invoke_vidddd:Nv,invoke_vidi:lv,invoke_vidiii:$_,invoke_vif:iy,invoke_vii:R_,invoke_viid:sv,invoke_viiddidi:Bv,invoke_viiddii:gv,invoke_viidi:rv,invoke_viidii:k_,invoke_viidiii:bv,invoke_viidiiid:xv,invoke_viidiiiii:Y_,invoke_viidiiiiidi:Mv,invoke_viidiiiiiiii:q_,invoke_viii:M_,invoke_viiid:V_,invoke_viiidd:Ov,invoke_viiidi:iv,invoke_viiididdddddd:Sv,invoke_viiidiiiiiiii:yv,invoke_viiii:F_,invoke_viiiiddd:kv,invoke_viiiidi:ty,invoke_viiiifi:ny,invoke_viiiii:C_,invoke_viiiiid:z_,invoke_viiiiii:D_,invoke_viiiiiii:O_,invoke_viiiiiiii:ov,invoke_viiiiiiiii:Hv,invoke_viiiiiiiiii:Wv,invoke_viiiiiiiiiidddiiiiiiiii:vv,invoke_viiiiiiiiiiid:H_,invoke_viiiiiiiiiiii:Kv,invoke_viiiiiiiiiiiii:Yv,invoke_viiiiiiiiiiiiii:Zv,invoke_viiiiiiiiiiiiiii:hy,invoke_viiiiiiiiiiiiiiiiii:Jv,invoke_viiij:L_,invoke_viij:ry,invoke_viijii:oy,invoke_vij:Xv,llvm_eh_typeid_for:i_},Or=await Fe();function b_(o,a,d){var _=ue();try{return Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function M_(o,a,d,_){var S=ue();try{Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function w_(o,a){var d=ue();try{return Se(o)(a)}catch(_){if(se(d),!(_ instanceof U))throw _;xe(1,0)}}function E_(o,a){var d=ue();try{Se(o)(a)}catch(_){if(se(d),!(_ instanceof U))throw _;xe(1,0)}}function T_(o){var a=ue();try{Se(o)()}catch(d){if(se(a),!(d instanceof U))throw d;xe(1,0)}}function A_(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function C_(o,a,d,_,S,E){var D=ue();try{Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function R_(o,a,d){var _=ue();try{Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function P_(o,a,d,_,S,E){var D=ue();try{return Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function I_(o){var a=ue();try{return Se(o)()}catch(d){if(se(a),!(d instanceof U))throw d;xe(1,0)}}function D_(o,a,d,_,S,E,D){var L=ue();try{Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function F_(o,a,d,_,S){var E=ue();try{Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function L_(o,a,d,_,S){var E=ue();try{Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function U_(o,a,d,_,S){var E=ue();try{return Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function N_(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function O_(o,a,d,_,S,E,D,L){var z=ue();try{Se(o)(a,d,_,S,E,D,L)}catch(J){if(se(z),!(J instanceof U))throw J;xe(1,0)}}function k_(o,a,d,_,S,E){var D=ue();try{Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function B_(o,a,d,_,S,E,D){var L=ue();try{return Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function z_(o,a,d,_,S,E,D){var L=ue();try{Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function V_(o,a,d,_,S){var E=ue();try{Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function H_(o,a,d,_,S,E,D,L,z,J,ne,he,pe){var fe=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe)}catch(ve){if(se(fe),!(ve instanceof U))throw ve;xe(1,0)}}function G_(o,a,d,_,S,E,D,L,z,J){var ne=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J)}catch(he){if(se(ne),!(he instanceof U))throw he;xe(1,0)}}function W_(o,a,d,_,S,E,D,L,z,J,ne,he,pe){var fe=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe)}catch(ve){if(se(fe),!(ve instanceof U))throw ve;xe(1,0)}}function X_(o,a,d,_,S,E,D){var L=ue();try{return Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function q_(o,a,d,_,S,E,D,L,z,J,ne,he){var pe=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he)}catch(fe){if(se(pe),!(fe instanceof U))throw fe;xe(1,0)}}function $_(o,a,d,_,S,E){var D=ue();try{Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function Y_(o,a,d,_,S,E,D,L,z){var J=ue();try{Se(o)(a,d,_,S,E,D,L,z)}catch(ne){if(se(J),!(ne instanceof U))throw ne;xe(1,0)}}function Z_(o,a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe,yt,gt,Bt,Tt,En,nn){var Dn=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe,yt,gt,Bt,Tt,En,nn)}catch(Nt){if(se(Dn),!(Nt instanceof U))throw Nt;xe(1,0)}}function J_(o,a,d,_,S,E,D,L,z,J,ne,he){var pe=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he)}catch(fe){if(se(pe),!(fe instanceof U))throw fe;xe(1,0)}}function j_(o,a,d,_,S,E,D){var L=ue();try{return Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function K_(o,a,d,_,S,E,D,L,z,J,ne,he){var pe=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he)}catch(fe){if(se(pe),!(fe instanceof U))throw fe;xe(1,0)}}function Q_(o,a,d,_,S,E){var D=ue();try{return Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function ev(o,a,d,_,S,E,D,L,z,J){var ne=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J)}catch(he){if(se(ne),!(he instanceof U))throw he;xe(1,0)}}function tv(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function nv(o,a,d){var _=ue();try{return Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function iv(o,a,d,_,S,E){var D=ue();try{Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function rv(o,a,d,_,S){var E=ue();try{Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function sv(o,a,d,_){var S=ue();try{Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function ov(o,a,d,_,S,E,D,L,z){var J=ue();try{Se(o)(a,d,_,S,E,D,L,z)}catch(ne){if(se(J),!(ne instanceof U))throw ne;xe(1,0)}}function av(o,a,d,_,S,E,D,L,z){var J=ue();try{return Se(o)(a,d,_,S,E,D,L,z)}catch(ne){if(se(J),!(ne instanceof U))throw ne;xe(1,0)}}function cv(o,a,d,_,S,E,D){var L=ue();try{return Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function lv(o,a,d,_){var S=ue();try{Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function hv(o,a,d,_,S){var E=ue();try{return Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function uv(o,a,d,_,S){var E=ue();try{return Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function fv(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function dv(o,a,d,_,S,E){var D=ue();try{return Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function pv(o,a){var d=ue();try{return Se(o)(a)}catch(_){if(se(d),!(_ instanceof U))throw _;xe(1,0)}}function mv(o,a,d,_,S,E,D,L){var z=ue();try{return Se(o)(a,d,_,S,E,D,L)}catch(J){if(se(z),!(J instanceof U))throw J;xe(1,0)}}function gv(o,a,d,_,S,E,D){var L=ue();try{Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function _v(o,a,d,_,S,E,D,L,z,J,ne,he){var pe=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he)}catch(fe){if(se(pe),!(fe instanceof U))throw fe;xe(1,0)}}function vv(o,a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe,yt,gt,Bt,Tt,En,nn,Dn){var Nt=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe,yt,gt,Bt,Tt,En,nn,Dn)}catch(ao){if(se(Nt),!(ao instanceof U))throw ao;xe(1,0)}}function yv(o,a,d,_,S,E,D,L,z,J,ne,he,pe){var fe=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe)}catch(ve){if(se(fe),!(ve instanceof U))throw ve;xe(1,0)}}function xv(o,a,d,_,S,E,D,L){var z=ue();try{Se(o)(a,d,_,S,E,D,L)}catch(J){if(se(z),!(J instanceof U))throw J;xe(1,0)}}function Sv(o,a,d,_,S,E,D,L,z,J,ne,he,pe){var fe=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe)}catch(ve){if(se(fe),!(ve instanceof U))throw ve;xe(1,0)}}function bv(o,a,d,_,S,E,D){var L=ue();try{Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function Mv(o,a,d,_,S,E,D,L,z,J,ne){var he=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne)}catch(pe){if(se(he),!(pe instanceof U))throw pe;xe(1,0)}}function wv(o,a,d,_,S,E,D,L){var z=ue();try{return Se(o)(a,d,_,S,E,D,L)}catch(J){if(se(z),!(J instanceof U))throw J;xe(1,0)}}function Ev(o,a,d){var _=ue();try{return Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function Tv(o,a,d){var _=ue();try{Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function Av(o,a,d,_,S,E,D){var L=ue();try{return Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function Cv(o,a){var d=ue();try{return Se(o)(a)}catch(_){if(se(d),!(_ instanceof U))throw _;xe(1,0)}}function Rv(o,a,d,_,S,E,D,L,z,J,ne){var he=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne)}catch(pe){if(se(he),!(pe instanceof U))throw pe;xe(1,0)}}function Pv(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function Iv(o,a,d,_,S,E,D,L,z,J){var ne=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J)}catch(he){if(se(ne),!(he instanceof U))throw he;xe(1,0)}}function Dv(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function Fv(o,a,d,_,S,E){var D=ue();try{return Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function Lv(o,a,d,_,S){var E=ue();try{return Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;return xe(1,0),0n}}function Uv(o,a,d,_,S){var E=ue();try{Se(o)(a,d,_,S)}catch(D){if(se(E),!(D instanceof U))throw D;xe(1,0)}}function Nv(o,a,d,_,S,E){var D=ue();try{Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function Ov(o,a,d,_,S,E){var D=ue();try{Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function kv(o,a,d,_,S,E,D,L){var z=ue();try{Se(o)(a,d,_,S,E,D,L)}catch(J){if(se(z),!(J instanceof U))throw J;xe(1,0)}}function Bv(o,a,d,_,S,E,D,L){var z=ue();try{Se(o)(a,d,_,S,E,D,L)}catch(J){if(se(z),!(J instanceof U))throw J;xe(1,0)}}function zv(o,a,d,_,S,E){var D=ue();try{return Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function Vv(o,a,d,_,S,E,D,L,z,J){var ne=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J)}catch(he){if(se(ne),!(he instanceof U))throw he;xe(1,0)}}function Hv(o,a,d,_,S,E,D,L,z,J){var ne=ue();try{Se(o)(a,d,_,S,E,D,L,z,J)}catch(he){if(se(ne),!(he instanceof U))throw he;xe(1,0)}}function Gv(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function Wv(o,a,d,_,S,E,D,L,z,J,ne){var he=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne)}catch(pe){if(se(he),!(pe instanceof U))throw pe;xe(1,0)}}function Xv(o,a,d){var _=ue();try{Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function qv(o,a,d,_,S,E,D,L,z,J,ne,he,pe,fe){var ve=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe,fe)}catch(Qe){if(se(ve),!(Qe instanceof U))throw Qe;xe(1,0)}}function $v(o,a,d){var _=ue();try{return Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;return xe(1,0),0n}}function Yv(o,a,d,_,S,E,D,L,z,J,ne,he,pe,fe){var ve=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe,fe)}catch(Qe){if(se(ve),!(Qe instanceof U))throw Qe;xe(1,0)}}function Zv(o,a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve){var Qe=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve)}catch(yt){if(se(Qe),!(yt instanceof U))throw yt;xe(1,0)}}function Jv(o,a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe,yt,gt,Bt){var Tt=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe,yt,gt,Bt)}catch(En){if(se(Tt),!(En instanceof U))throw En;xe(1,0)}}function jv(o,a){var d=ue();try{return Se(o)(a)}catch(_){if(se(d),!(_ instanceof U))throw _;return xe(1,0),0n}}function Kv(o,a,d,_,S,E,D,L,z,J,ne,he,pe){var fe=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe)}catch(ve){if(se(fe),!(ve instanceof U))throw ve;xe(1,0)}}function Qv(o,a,d,_,S,E,D,L,z,J){var ne=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J)}catch(he){if(se(ne),!(he instanceof U))throw he;xe(1,0)}}function ey(o,a,d){var _=ue();try{return Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function ty(o,a,d,_,S,E,D){var L=ue();try{Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function ny(o,a,d,_,S,E,D){var L=ue();try{Se(o)(a,d,_,S,E,D)}catch(z){if(se(L),!(z instanceof U))throw z;xe(1,0)}}function iy(o,a,d){var _=ue();try{Se(o)(a,d)}catch(S){if(se(_),!(S instanceof U))throw S;xe(1,0)}}function ry(o,a,d,_){var S=ue();try{Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function sy(o){var a=ue();try{return Se(o)()}catch(d){if(se(a),!(d instanceof U))throw d;return xe(1,0),0n}}function oy(o,a,d,_,S,E){var D=ue();try{Se(o)(a,d,_,S,E)}catch(L){if(se(D),!(L instanceof U))throw L;xe(1,0)}}function ay(o,a,d,_,S,E,D,L,z,J,ne,he,pe){var fe=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe)}catch(ve){if(se(fe),!(ve instanceof U))throw ve;xe(1,0)}}function cy(o,a,d,_){var S=ue();try{return Se(o)(a,d,_)}catch(E){if(se(S),!(E instanceof U))throw E;xe(1,0)}}function ly(o,a,d,_,S,E,D,L,z,J,ne,he){var pe=ue();try{return Se(o)(a,d,_,S,E,D,L,z,J,ne,he)}catch(fe){if(se(pe),!(fe instanceof U))throw fe;xe(1,0)}}function hy(o,a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe){var yt=ue();try{Se(o)(a,d,_,S,E,D,L,z,J,ne,he,pe,fe,ve,Qe)}catch(gt){if(se(yt),!(gt instanceof U))throw gt;xe(1,0)}}var rd;function uy(){Jf(),A()}function lh(){if(Rt>0){V=lh;return}if(uy(),ke(),Rt>0){V=lh;return}function o(){F(!rd),rd=!0,t.calledRun=!0,!C&&(ht(),at?.(t),t.onRuntimeInitialized?.(),q("onRuntimeInitialized"),F(!t._main,'compiled without a main, but one is present. if you added it from JS, use Module["onRuntimeInitialized"]'),Vt())}t.setStatus?(t.setStatus("Running..."),setTimeout(()=>{setTimeout(()=>t.setStatus(""),1),o()},1)):o(),B()}function fy(){var o=w,a=M,d=!1;w=M=_=>{d=!0};try{oh(0),["stdout","stderr"].forEach(_=>{var S=I.analyzePath("/dev/"+_);if(S){var E=S.object,D=E.rdev,L=ot.ttys[D];L?.output?.length&&(d=!0)}})}catch{}w=o,M=a,d&&mt("stdio streams had content in them that was not flushed. you should set EXIT_RUNTIME to 1 (see the Emscripten FAQ), or make sure to emit a newline when you printf etc.")}function dy(){if(t.preInit)for(typeof t.preInit=="function"&&(t.preInit=[t.preInit]);t.preInit.length>0;)t.preInit.shift()();q("preInit")}dy(),lh(),Be?e=t:e=new Promise((o,a)=>{at=o,rt=a});for(let o of Object.keys(t))o in i||Object.defineProperty(i,o,{configurable:!0,get(){oe(`Access to module property ('${o}') is no longer possible via the module constructor argument; Instead, use the result of the module constructor.`)}});return e}),qd=ix;async function EE(){let i=await fetch(new URL("engine.wasm",import.meta.url));if(!i.ok)throw Error("Unable to load the MuJoCo engine ("+i.status+")");return await qd({wasmBinary:new Uint8Array(await i.arrayBuffer())})}var _p=0,xu=1,vp=2;var Su=1,yp=2,Oi=3,hi=0,cn=1,wn=2,rr=0,qr=1,bu=2,Mu=3,wu=4,xp=5,Sr=100,Sp=101,bp=102,Mp=103,wp=104,Ep=200,Tp=201,Ap=202,Cp=203,mc=204,gc=205,Rp=206,Pp=207,Ip=208,Dp=209,Fp=210,Lp=211,Up=212,Np=213,Op=214,Bc=0,zc=1,Vc=2,$r=3,Hc=4,Gc=5,Wc=6,Xc=7,qc=0,kp=1,Bp=2,sr=0,zp=1,Vp=2,Hp=3,Gp=4,Wp=5,Xp=6,qp=7;var Eu=300,jr=301,Kr=302,$c=303,Yc=304,na=306,Ns=1e3,xr=1001,_c=1002,Cn=1003,$p=1004;var ia=1005;var Bn=1006,Zc=1007;var ki=1008;var pi=1009,Tu=1010,Au=1011,Ws=1012,Jc=1013,Tr=1014,mi=1015,Xs=1016,jc=1017,Kc=1018,qs=1020,Cu=35902,Ru=35899,Pu=1021,Iu=1022,Rn=1023,Os=1026,$s=1027,Qc=1028,el=1029,Du=1030,tl=1031;var nl=1033,ra=33776,sa=33777,oa=33778,aa=33779,il=35840,rl=35841,sl=35842,ol=35843,al=36196,cl=37492,ll=37496,hl=37808,ul=37809,fl=37810,dl=37811,pl=37812,ml=37813,gl=37814,_l=37815,vl=37816,yl=37817,xl=37818,Sl=37819,bl=37820,Ml=37821,wl=36492,El=36494,Tl=36495,Al=36283,Cl=36284,Rl=36285,Pl=36286;var Po=2300,vc=2301,pc=2302,ru=2400,su=2401,ou=2402;var Yp=3200,Zp=3201;var Il=0,Jp=1,or="",xn="srgb",Yr="srgb-linear",Io="linear",It="srgb";var Xr=7680;var au=519,jp=512,Kp=513,Qp=514,Fu=515,em=516,tm=517,nm=518,im=519,cu=35044,rx=35048;var Lu="300 es",ci=2e3,Do=2001;var nr=class{addEventListener(e,t){this._listeners===void 0&&(this._listeners={});let n=this._listeners;n[e]===void 0&&(n[e]=[]),n[e].indexOf(t)===-1&&n[e].push(t)}hasEventListener(e,t){let n=this._listeners;return n===void 0?!1:n[e]!==void 0&&n[e].indexOf(t)!==-1}removeEventListener(e,t){let n=this._listeners;if(n===void 0)return;let r=n[e];if(r!==void 0){let s=r.indexOf(t);s!==-1&&r.splice(s,1)}}dispatchEvent(e){let t=this._listeners;if(t===void 0)return;let n=t[e.type];if(n!==void 0){e.target=this;let r=n.slice(0);for(let s=0,c=r.length;s<c;s++)r[s].call(this,e);e.target=null}}},mn=["00","01","02","03","04","05","06","07","08","09","0a","0b","0c","0d","0e","0f","10","11","12","13","14","15","16","17","18","19","1a","1b","1c","1d","1e","1f","20","21","22","23","24","25","26","27","28","29","2a","2b","2c","2d","2e","2f","30","31","32","33","34","35","36","37","38","39","3a","3b","3c","3d","3e","3f","40","41","42","43","44","45","46","47","48","49","4a","4b","4c","4d","4e","4f","50","51","52","53","54","55","56","57","58","59","5a","5b","5c","5d","5e","5f","60","61","62","63","64","65","66","67","68","69","6a","6b","6c","6d","6e","6f","70","71","72","73","74","75","76","77","78","79","7a","7b","7c","7d","7e","7f","80","81","82","83","84","85","86","87","88","89","8a","8b","8c","8d","8e","8f","90","91","92","93","94","95","96","97","98","99","9a","9b","9c","9d","9e","9f","a0","a1","a2","a3","a4","a5","a6","a7","a8","a9","aa","ab","ac","ad","ae","af","b0","b1","b2","b3","b4","b5","b6","b7","b8","b9","ba","bb","bc","bd","be","bf","c0","c1","c2","c3","c4","c5","c6","c7","c8","c9","ca","cb","cc","cd","ce","cf","d0","d1","d2","d3","d4","d5","d6","d7","d8","d9","da","db","dc","dd","de","df","e0","e1","e2","e3","e4","e5","e6","e7","e8","e9","ea","eb","ec","ed","ee","ef","f0","f1","f2","f3","f4","f5","f6","f7","f8","f9","fa","fb","fc","fd","fe","ff"];var Fh=Math.PI/180,yc=180/Math.PI;function ca(){let i=Math.random()*4294967295|0,e=Math.random()*4294967295|0,t=Math.random()*4294967295|0,n=Math.random()*4294967295|0;return(mn[i&255]+mn[i>>8&255]+mn[i>>16&255]+mn[i>>24&255]+"-"+mn[e&255]+mn[e>>8&255]+"-"+mn[e>>16&15|64]+mn[e>>24&255]+"-"+mn[t&63|128]+mn[t>>8&255]+"-"+mn[t>>16&255]+mn[t>>24&255]+mn[n&255]+mn[n>>8&255]+mn[n>>16&255]+mn[n>>24&255]).toLowerCase()}function St(i,e,t){return Math.max(e,Math.min(t,i))}function sx(i,e){return(i%e+e)%e}function Lh(i,e,t){return(1-t)*i+t*e}function bo(i,e){switch(e.constructor){case Float32Array:return i;case Uint32Array:return i/4294967295;case Uint16Array:return i/65535;case Uint8Array:return i/255;case Int32Array:return Math.max(i/2147483647,-1);case Int16Array:return Math.max(i/32767,-1);case Int8Array:return Math.max(i/127,-1);default:throw new Error("Invalid component type.")}}function Tn(i,e){switch(e.constructor){case Float32Array:return i;case Uint32Array:return Math.round(i*4294967295);case Uint16Array:return Math.round(i*65535);case Uint8Array:return Math.round(i*255);case Int32Array:return Math.round(i*2147483647);case Int16Array:return Math.round(i*32767);case Int8Array:return Math.round(i*127);default:throw new Error("Invalid component type.")}}var dt=class i{constructor(e=0,t=0){i.prototype.isVector2=!0,this.x=e,this.y=t}get width(){return this.x}set width(e){this.x=e}get height(){return this.y}set height(e){this.y=e}set(e,t){return this.x=e,this.y=t,this}setScalar(e){return this.x=e,this.y=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y)}copy(e){return this.x=e.x,this.y=e.y,this}add(e){return this.x+=e.x,this.y+=e.y,this}addScalar(e){return this.x+=e,this.y+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this}subScalar(e){return this.x-=e,this.y-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this}multiply(e){return this.x*=e.x,this.y*=e.y,this}multiplyScalar(e){return this.x*=e,this.y*=e,this}divide(e){return this.x/=e.x,this.y/=e.y,this}divideScalar(e){return this.multiplyScalar(1/e)}applyMatrix3(e){let t=this.x,n=this.y,r=e.elements;return this.x=r[0]*t+r[3]*n+r[6],this.y=r[1]*t+r[4]*n+r[7],this}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this}clamp(e,t){return this.x=St(this.x,e.x,t.x),this.y=St(this.y,e.y,t.y),this}clampScalar(e,t){return this.x=St(this.x,e,t),this.y=St(this.y,e,t),this}clampLength(e,t){let n=this.length();return this.divideScalar(n||1).multiplyScalar(St(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this}negate(){return this.x=-this.x,this.y=-this.y,this}dot(e){return this.x*e.x+this.y*e.y}cross(e){return this.x*e.y-this.y*e.x}lengthSq(){return this.x*this.x+this.y*this.y}length(){return Math.sqrt(this.x*this.x+this.y*this.y)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)}normalize(){return this.divideScalar(this.length()||1)}angle(){return Math.atan2(-this.y,-this.x)+Math.PI}angleTo(e){let t=Math.sqrt(this.lengthSq()*e.lengthSq());if(t===0)return Math.PI/2;let n=this.dot(e)/t;return Math.acos(St(n,-1,1))}distanceTo(e){return Math.sqrt(this.distanceToSquared(e))}distanceToSquared(e){let t=this.x-e.x,n=this.y-e.y;return t*t+n*n}manhattanDistanceTo(e){return Math.abs(this.x-e.x)+Math.abs(this.y-e.y)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this}equals(e){return e.x===this.x&&e.y===this.y}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this}rotateAround(e,t){let n=Math.cos(t),r=Math.sin(t),s=this.x-e.x,c=this.y-e.y;return this.x=s*n-c*r+e.x,this.y=s*r+c*n+e.y,this}random(){return this.x=Math.random(),this.y=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y}},Kn=class{constructor(e=0,t=0,n=0,r=1){this.isQuaternion=!0,this._x=e,this._y=t,this._z=n,this._w=r}static slerpFlat(e,t,n,r,s,c,l){let u=n[r+0],h=n[r+1],p=n[r+2],f=n[r+3],m=s[c+0],g=s[c+1],x=s[c+2],b=s[c+3];if(l===0){e[t+0]=u,e[t+1]=h,e[t+2]=p,e[t+3]=f;return}if(l===1){e[t+0]=m,e[t+1]=g,e[t+2]=x,e[t+3]=b;return}if(f!==b||u!==m||h!==g||p!==x){let y=1-l,v=u*m+h*g+p*x+f*b,T=v>=0?1:-1,w=1-v*v;if(w>Number.EPSILON){let R=Math.sqrt(w),C=Math.atan2(R,v*T);y=Math.sin(y*C)/R,l=Math.sin(l*C)/R}let M=l*T;if(u=u*y+m*M,h=h*y+g*M,p=p*y+x*M,f=f*y+b*M,y===1-l){let R=1/Math.sqrt(u*u+h*h+p*p+f*f);u*=R,h*=R,p*=R,f*=R}}e[t]=u,e[t+1]=h,e[t+2]=p,e[t+3]=f}static multiplyQuaternionsFlat(e,t,n,r,s,c){let l=n[r],u=n[r+1],h=n[r+2],p=n[r+3],f=s[c],m=s[c+1],g=s[c+2],x=s[c+3];return e[t]=l*x+p*f+u*g-h*m,e[t+1]=u*x+p*m+h*f-l*g,e[t+2]=h*x+p*g+l*m-u*f,e[t+3]=p*x-l*f-u*m-h*g,e}get x(){return this._x}set x(e){this._x=e,this._onChangeCallback()}get y(){return this._y}set y(e){this._y=e,this._onChangeCallback()}get z(){return this._z}set z(e){this._z=e,this._onChangeCallback()}get w(){return this._w}set w(e){this._w=e,this._onChangeCallback()}set(e,t,n,r){return this._x=e,this._y=t,this._z=n,this._w=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._w)}copy(e){return this._x=e.x,this._y=e.y,this._z=e.z,this._w=e.w,this._onChangeCallback(),this}setFromEuler(e,t=!0){let n=e._x,r=e._y,s=e._z,c=e._order,l=Math.cos,u=Math.sin,h=l(n/2),p=l(r/2),f=l(s/2),m=u(n/2),g=u(r/2),x=u(s/2);switch(c){case"XYZ":this._x=m*p*f+h*g*x,this._y=h*g*f-m*p*x,this._z=h*p*x+m*g*f,this._w=h*p*f-m*g*x;break;case"YXZ":this._x=m*p*f+h*g*x,this._y=h*g*f-m*p*x,this._z=h*p*x-m*g*f,this._w=h*p*f+m*g*x;break;case"ZXY":this._x=m*p*f-h*g*x,this._y=h*g*f+m*p*x,this._z=h*p*x+m*g*f,this._w=h*p*f-m*g*x;break;case"ZYX":this._x=m*p*f-h*g*x,this._y=h*g*f+m*p*x,this._z=h*p*x-m*g*f,this._w=h*p*f+m*g*x;break;case"YZX":this._x=m*p*f+h*g*x,this._y=h*g*f+m*p*x,this._z=h*p*x-m*g*f,this._w=h*p*f-m*g*x;break;case"XZY":this._x=m*p*f-h*g*x,this._y=h*g*f-m*p*x,this._z=h*p*x+m*g*f,this._w=h*p*f+m*g*x;break;default:console.warn("THREE.Quaternion: .setFromEuler() encountered an unknown order: "+c)}return t===!0&&this._onChangeCallback(),this}setFromAxisAngle(e,t){let n=t/2,r=Math.sin(n);return this._x=e.x*r,this._y=e.y*r,this._z=e.z*r,this._w=Math.cos(n),this._onChangeCallback(),this}setFromRotationMatrix(e){let t=e.elements,n=t[0],r=t[4],s=t[8],c=t[1],l=t[5],u=t[9],h=t[2],p=t[6],f=t[10],m=n+l+f;if(m>0){let g=.5/Math.sqrt(m+1);this._w=.25/g,this._x=(p-u)*g,this._y=(s-h)*g,this._z=(c-r)*g}else if(n>l&&n>f){let g=2*Math.sqrt(1+n-l-f);this._w=(p-u)/g,this._x=.25*g,this._y=(r+c)/g,this._z=(s+h)/g}else if(l>f){let g=2*Math.sqrt(1+l-n-f);this._w=(s-h)/g,this._x=(r+c)/g,this._y=.25*g,this._z=(u+p)/g}else{let g=2*Math.sqrt(1+f-n-l);this._w=(c-r)/g,this._x=(s+h)/g,this._y=(u+p)/g,this._z=.25*g}return this._onChangeCallback(),this}setFromUnitVectors(e,t){let n=e.dot(t)+1;return n<1e-8?(n=0,Math.abs(e.x)>Math.abs(e.z)?(this._x=-e.y,this._y=e.x,this._z=0,this._w=n):(this._x=0,this._y=-e.z,this._z=e.y,this._w=n)):(this._x=e.y*t.z-e.z*t.y,this._y=e.z*t.x-e.x*t.z,this._z=e.x*t.y-e.y*t.x,this._w=n),this.normalize()}angleTo(e){return 2*Math.acos(Math.abs(St(this.dot(e),-1,1)))}rotateTowards(e,t){let n=this.angleTo(e);if(n===0)return this;let r=Math.min(1,t/n);return this.slerp(e,r),this}identity(){return this.set(0,0,0,1)}invert(){return this.conjugate()}conjugate(){return this._x*=-1,this._y*=-1,this._z*=-1,this._onChangeCallback(),this}dot(e){return this._x*e._x+this._y*e._y+this._z*e._z+this._w*e._w}lengthSq(){return this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w}length(){return Math.sqrt(this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w)}normalize(){let e=this.length();return e===0?(this._x=0,this._y=0,this._z=0,this._w=1):(e=1/e,this._x=this._x*e,this._y=this._y*e,this._z=this._z*e,this._w=this._w*e),this._onChangeCallback(),this}multiply(e){return this.multiplyQuaternions(this,e)}premultiply(e){return this.multiplyQuaternions(e,this)}multiplyQuaternions(e,t){let n=e._x,r=e._y,s=e._z,c=e._w,l=t._x,u=t._y,h=t._z,p=t._w;return this._x=n*p+c*l+r*h-s*u,this._y=r*p+c*u+s*l-n*h,this._z=s*p+c*h+n*u-r*l,this._w=c*p-n*l-r*u-s*h,this._onChangeCallback(),this}slerp(e,t){if(t===0)return this;if(t===1)return this.copy(e);let n=this._x,r=this._y,s=this._z,c=this._w,l=c*e._w+n*e._x+r*e._y+s*e._z;if(l<0?(this._w=-e._w,this._x=-e._x,this._y=-e._y,this._z=-e._z,l=-l):this.copy(e),l>=1)return this._w=c,this._x=n,this._y=r,this._z=s,this;let u=1-l*l;if(u<=Number.EPSILON){let g=1-t;return this._w=g*c+t*this._w,this._x=g*n+t*this._x,this._y=g*r+t*this._y,this._z=g*s+t*this._z,this.normalize(),this}let h=Math.sqrt(u),p=Math.atan2(h,l),f=Math.sin((1-t)*p)/h,m=Math.sin(t*p)/h;return this._w=c*f+this._w*m,this._x=n*f+this._x*m,this._y=r*f+this._y*m,this._z=s*f+this._z*m,this._onChangeCallback(),this}slerpQuaternions(e,t,n){return this.copy(e).slerp(t,n)}random(){let e=2*Math.PI*Math.random(),t=2*Math.PI*Math.random(),n=Math.random(),r=Math.sqrt(1-n),s=Math.sqrt(n);return this.set(r*Math.sin(e),r*Math.cos(e),s*Math.sin(t),s*Math.cos(t))}equals(e){return e._x===this._x&&e._y===this._y&&e._z===this._z&&e._w===this._w}fromArray(e,t=0){return this._x=e[t],this._y=e[t+1],this._z=e[t+2],this._w=e[t+3],this._onChangeCallback(),this}toArray(e=[],t=0){return e[t]=this._x,e[t+1]=this._y,e[t+2]=this._z,e[t+3]=this._w,e}fromBufferAttribute(e,t){return this._x=e.getX(t),this._y=e.getY(t),this._z=e.getZ(t),this._w=e.getW(t),this._onChangeCallback(),this}toJSON(){return this.toArray()}_onChange(e){return this._onChangeCallback=e,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._w}},K=class i{constructor(e=0,t=0,n=0){i.prototype.isVector3=!0,this.x=e,this.y=t,this.z=n}set(e,t,n){return n===void 0&&(n=this.z),this.x=e,this.y=t,this.z=n,this}setScalar(e){return this.x=e,this.y=e,this.z=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setZ(e){return this.z=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;case 2:this.z=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;case 2:return this.z;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y,this.z)}copy(e){return this.x=e.x,this.y=e.y,this.z=e.z,this}add(e){return this.x+=e.x,this.y+=e.y,this.z+=e.z,this}addScalar(e){return this.x+=e,this.y+=e,this.z+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this.z=e.z+t.z,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this.z+=e.z*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this.z-=e.z,this}subScalar(e){return this.x-=e,this.y-=e,this.z-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this.z=e.z-t.z,this}multiply(e){return this.x*=e.x,this.y*=e.y,this.z*=e.z,this}multiplyScalar(e){return this.x*=e,this.y*=e,this.z*=e,this}multiplyVectors(e,t){return this.x=e.x*t.x,this.y=e.y*t.y,this.z=e.z*t.z,this}applyEuler(e){return this.applyQuaternion($d.setFromEuler(e))}applyAxisAngle(e,t){return this.applyQuaternion($d.setFromAxisAngle(e,t))}applyMatrix3(e){let t=this.x,n=this.y,r=this.z,s=e.elements;return this.x=s[0]*t+s[3]*n+s[6]*r,this.y=s[1]*t+s[4]*n+s[7]*r,this.z=s[2]*t+s[5]*n+s[8]*r,this}applyNormalMatrix(e){return this.applyMatrix3(e).normalize()}applyMatrix4(e){let t=this.x,n=this.y,r=this.z,s=e.elements,c=1/(s[3]*t+s[7]*n+s[11]*r+s[15]);return this.x=(s[0]*t+s[4]*n+s[8]*r+s[12])*c,this.y=(s[1]*t+s[5]*n+s[9]*r+s[13])*c,this.z=(s[2]*t+s[6]*n+s[10]*r+s[14])*c,this}applyQuaternion(e){let t=this.x,n=this.y,r=this.z,s=e.x,c=e.y,l=e.z,u=e.w,h=2*(c*r-l*n),p=2*(l*t-s*r),f=2*(s*n-c*t);return this.x=t+u*h+c*f-l*p,this.y=n+u*p+l*h-s*f,this.z=r+u*f+s*p-c*h,this}project(e){return this.applyMatrix4(e.matrixWorldInverse).applyMatrix4(e.projectionMatrix)}unproject(e){return this.applyMatrix4(e.projectionMatrixInverse).applyMatrix4(e.matrixWorld)}transformDirection(e){let t=this.x,n=this.y,r=this.z,s=e.elements;return this.x=s[0]*t+s[4]*n+s[8]*r,this.y=s[1]*t+s[5]*n+s[9]*r,this.z=s[2]*t+s[6]*n+s[10]*r,this.normalize()}divide(e){return this.x/=e.x,this.y/=e.y,this.z/=e.z,this}divideScalar(e){return this.multiplyScalar(1/e)}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this.z=Math.min(this.z,e.z),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this.z=Math.max(this.z,e.z),this}clamp(e,t){return this.x=St(this.x,e.x,t.x),this.y=St(this.y,e.y,t.y),this.z=St(this.z,e.z,t.z),this}clampScalar(e,t){return this.x=St(this.x,e,t),this.y=St(this.y,e,t),this.z=St(this.z,e,t),this}clampLength(e,t){let n=this.length();return this.divideScalar(n||1).multiplyScalar(St(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this}dot(e){return this.x*e.x+this.y*e.y+this.z*e.z}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)}normalize(){return this.divideScalar(this.length()||1)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this.z+=(e.z-this.z)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this.z=e.z+(t.z-e.z)*n,this}cross(e){return this.crossVectors(this,e)}crossVectors(e,t){let n=e.x,r=e.y,s=e.z,c=t.x,l=t.y,u=t.z;return this.x=r*u-s*l,this.y=s*c-n*u,this.z=n*l-r*c,this}projectOnVector(e){let t=e.lengthSq();if(t===0)return this.set(0,0,0);let n=e.dot(this)/t;return this.copy(e).multiplyScalar(n)}projectOnPlane(e){return Uh.copy(this).projectOnVector(e),this.sub(Uh)}reflect(e){return this.sub(Uh.copy(e).multiplyScalar(2*this.dot(e)))}angleTo(e){let t=Math.sqrt(this.lengthSq()*e.lengthSq());if(t===0)return Math.PI/2;let n=this.dot(e)/t;return Math.acos(St(n,-1,1))}distanceTo(e){return Math.sqrt(this.distanceToSquared(e))}distanceToSquared(e){let t=this.x-e.x,n=this.y-e.y,r=this.z-e.z;return t*t+n*n+r*r}manhattanDistanceTo(e){return Math.abs(this.x-e.x)+Math.abs(this.y-e.y)+Math.abs(this.z-e.z)}setFromSpherical(e){return this.setFromSphericalCoords(e.radius,e.phi,e.theta)}setFromSphericalCoords(e,t,n){let r=Math.sin(t)*e;return this.x=r*Math.sin(n),this.y=Math.cos(t)*e,this.z=r*Math.cos(n),this}setFromCylindrical(e){return this.setFromCylindricalCoords(e.radius,e.theta,e.y)}setFromCylindricalCoords(e,t,n){return this.x=e*Math.sin(t),this.y=n,this.z=e*Math.cos(t),this}setFromMatrixPosition(e){let t=e.elements;return this.x=t[12],this.y=t[13],this.z=t[14],this}setFromMatrixScale(e){let t=this.setFromMatrixColumn(e,0).length(),n=this.setFromMatrixColumn(e,1).length(),r=this.setFromMatrixColumn(e,2).length();return this.x=t,this.y=n,this.z=r,this}setFromMatrixColumn(e,t){return this.fromArray(e.elements,t*4)}setFromMatrix3Column(e,t){return this.fromArray(e.elements,t*3)}setFromEuler(e){return this.x=e._x,this.y=e._y,this.z=e._z,this}setFromColor(e){return this.x=e.r,this.y=e.g,this.z=e.b,this}equals(e){return e.x===this.x&&e.y===this.y&&e.z===this.z}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this.z=e[t+2],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e[t+2]=this.z,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this.z=e.getZ(t),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this}randomDirection(){let e=Math.random()*Math.PI*2,t=Math.random()*2-1,n=Math.sqrt(1-t*t);return this.x=n*Math.cos(e),this.y=t,this.z=n*Math.sin(e),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z}},Uh=new K,$d=new Kn,ft=class i{constructor(e,t,n,r,s,c,l,u,h){i.prototype.isMatrix3=!0,this.elements=[1,0,0,0,1,0,0,0,1],e!==void 0&&this.set(e,t,n,r,s,c,l,u,h)}set(e,t,n,r,s,c,l,u,h){let p=this.elements;return p[0]=e,p[1]=r,p[2]=l,p[3]=t,p[4]=s,p[5]=u,p[6]=n,p[7]=c,p[8]=h,this}identity(){return this.set(1,0,0,0,1,0,0,0,1),this}copy(e){let t=this.elements,n=e.elements;return t[0]=n[0],t[1]=n[1],t[2]=n[2],t[3]=n[3],t[4]=n[4],t[5]=n[5],t[6]=n[6],t[7]=n[7],t[8]=n[8],this}extractBasis(e,t,n){return e.setFromMatrix3Column(this,0),t.setFromMatrix3Column(this,1),n.setFromMatrix3Column(this,2),this}setFromMatrix4(e){let t=e.elements;return this.set(t[0],t[4],t[8],t[1],t[5],t[9],t[2],t[6],t[10]),this}multiply(e){return this.multiplyMatrices(this,e)}premultiply(e){return this.multiplyMatrices(e,this)}multiplyMatrices(e,t){let n=e.elements,r=t.elements,s=this.elements,c=n[0],l=n[3],u=n[6],h=n[1],p=n[4],f=n[7],m=n[2],g=n[5],x=n[8],b=r[0],y=r[3],v=r[6],T=r[1],w=r[4],M=r[7],R=r[2],C=r[5],O=r[8];return s[0]=c*b+l*T+u*R,s[3]=c*y+l*w+u*C,s[6]=c*v+l*M+u*O,s[1]=h*b+p*T+f*R,s[4]=h*y+p*w+f*C,s[7]=h*v+p*M+f*O,s[2]=m*b+g*T+x*R,s[5]=m*y+g*w+x*C,s[8]=m*v+g*M+x*O,this}multiplyScalar(e){let t=this.elements;return t[0]*=e,t[3]*=e,t[6]*=e,t[1]*=e,t[4]*=e,t[7]*=e,t[2]*=e,t[5]*=e,t[8]*=e,this}determinant(){let e=this.elements,t=e[0],n=e[1],r=e[2],s=e[3],c=e[4],l=e[5],u=e[6],h=e[7],p=e[8];return t*c*p-t*l*h-n*s*p+n*l*u+r*s*h-r*c*u}invert(){let e=this.elements,t=e[0],n=e[1],r=e[2],s=e[3],c=e[4],l=e[5],u=e[6],h=e[7],p=e[8],f=p*c-l*h,m=l*u-p*s,g=h*s-c*u,x=t*f+n*m+r*g;if(x===0)return this.set(0,0,0,0,0,0,0,0,0);let b=1/x;return e[0]=f*b,e[1]=(r*h-p*n)*b,e[2]=(l*n-r*c)*b,e[3]=m*b,e[4]=(p*t-r*u)*b,e[5]=(r*s-l*t)*b,e[6]=g*b,e[7]=(n*u-h*t)*b,e[8]=(c*t-n*s)*b,this}transpose(){let e,t=this.elements;return e=t[1],t[1]=t[3],t[3]=e,e=t[2],t[2]=t[6],t[6]=e,e=t[5],t[5]=t[7],t[7]=e,this}getNormalMatrix(e){return this.setFromMatrix4(e).invert().transpose()}transposeIntoArray(e){let t=this.elements;return e[0]=t[0],e[1]=t[3],e[2]=t[6],e[3]=t[1],e[4]=t[4],e[5]=t[7],e[6]=t[2],e[7]=t[5],e[8]=t[8],this}setUvTransform(e,t,n,r,s,c,l){let u=Math.cos(s),h=Math.sin(s);return this.set(n*u,n*h,-n*(u*c+h*l)+c+e,-r*h,r*u,-r*(-h*c+u*l)+l+t,0,0,1),this}scale(e,t){return this.premultiply(Nh.makeScale(e,t)),this}rotate(e){return this.premultiply(Nh.makeRotation(-e)),this}translate(e,t){return this.premultiply(Nh.makeTranslation(e,t)),this}makeTranslation(e,t){return e.isVector2?this.set(1,0,e.x,0,1,e.y,0,0,1):this.set(1,0,e,0,1,t,0,0,1),this}makeRotation(e){let t=Math.cos(e),n=Math.sin(e);return this.set(t,-n,0,n,t,0,0,0,1),this}makeScale(e,t){return this.set(e,0,0,0,t,0,0,0,1),this}equals(e){let t=this.elements,n=e.elements;for(let r=0;r<9;r++)if(t[r]!==n[r])return!1;return!0}fromArray(e,t=0){for(let n=0;n<9;n++)this.elements[n]=e[n+t];return this}toArray(e=[],t=0){let n=this.elements;return e[t]=n[0],e[t+1]=n[1],e[t+2]=n[2],e[t+3]=n[3],e[t+4]=n[4],e[t+5]=n[5],e[t+6]=n[6],e[t+7]=n[7],e[t+8]=n[8],e}clone(){return new this.constructor().fromArray(this.elements)}},Nh=new ft;function Uu(i){for(let e=i.length-1;e>=0;--e)if(i[e]>=65535)return!0;return!1}function Fo(i){return document.createElementNS("http://www.w3.org/1999/xhtml",i)}function rm(){let i=Fo("canvas");return i.style.display="block",i}var Yd={};function ks(i){i in Yd||(Yd[i]=!0,console.warn(i))}function sm(i,e,t){return new Promise(function(n,r){function s(){switch(i.clientWaitSync(e,i.SYNC_FLUSH_COMMANDS_BIT,0)){case i.WAIT_FAILED:r();break;case i.TIMEOUT_EXPIRED:setTimeout(s,t);break;default:n()}}setTimeout(s,t)})}var Zd=new ft().set(.4123908,.3575843,.1804808,.212639,.7151687,.0721923,.0193308,.1191948,.9505322),Jd=new ft().set(3.2409699,-1.5373832,-.4986108,-.9692436,1.8759675,.0415551,.0556301,-.203977,1.0569715);function ox(){let i={enabled:!0,workingColorSpace:Yr,spaces:{},convert:function(r,s,c){return this.enabled===!1||s===c||!s||!c||(this.spaces[s].transfer===It&&(r.r=tr(r.r),r.g=tr(r.g),r.b=tr(r.b)),this.spaces[s].primaries!==this.spaces[c].primaries&&(r.applyMatrix3(this.spaces[s].toXYZ),r.applyMatrix3(this.spaces[c].fromXYZ)),this.spaces[c].transfer===It&&(r.r=Us(r.r),r.g=Us(r.g),r.b=Us(r.b))),r},workingToColorSpace:function(r,s){return this.convert(r,this.workingColorSpace,s)},colorSpaceToWorking:function(r,s){return this.convert(r,s,this.workingColorSpace)},getPrimaries:function(r){return this.spaces[r].primaries},getTransfer:function(r){return r===or?Io:this.spaces[r].transfer},getToneMappingMode:function(r){return this.spaces[r].outputColorSpaceConfig.toneMappingMode||"standard"},getLuminanceCoefficients:function(r,s=this.workingColorSpace){return r.fromArray(this.spaces[s].luminanceCoefficients)},define:function(r){Object.assign(this.spaces,r)},_getMatrix:function(r,s,c){return r.copy(this.spaces[s].toXYZ).multiply(this.spaces[c].fromXYZ)},_getDrawingBufferColorSpace:function(r){return this.spaces[r].outputColorSpaceConfig.drawingBufferColorSpace},_getUnpackColorSpace:function(r=this.workingColorSpace){return this.spaces[r].workingColorSpaceConfig.unpackColorSpace},fromWorkingColorSpace:function(r,s){return ks("THREE.ColorManagement: .fromWorkingColorSpace() has been renamed to .workingToColorSpace()."),i.workingToColorSpace(r,s)},toWorkingColorSpace:function(r,s){return ks("THREE.ColorManagement: .toWorkingColorSpace() has been renamed to .colorSpaceToWorking()."),i.colorSpaceToWorking(r,s)}},e=[.64,.33,.3,.6,.15,.06],t=[.2126,.7152,.0722],n=[.3127,.329];return i.define({[Yr]:{primaries:e,whitePoint:n,transfer:Io,toXYZ:Zd,fromXYZ:Jd,luminanceCoefficients:t,workingColorSpaceConfig:{unpackColorSpace:xn},outputColorSpaceConfig:{drawingBufferColorSpace:xn}},[xn]:{primaries:e,whitePoint:n,transfer:It,toXYZ:Zd,fromXYZ:Jd,luminanceCoefficients:t,outputColorSpaceConfig:{drawingBufferColorSpace:xn}}}),i}var wt=ox();function tr(i){return i<.04045?i*.0773993808:Math.pow(i*.9478672986+.0521327014,2.4)}function Us(i){return i<.0031308?i*12.92:1.055*Math.pow(i,.41666)-.055}var bs,xc=class{static getDataURL(e,t="image/png"){if(/^data:/i.test(e.src)||typeof HTMLCanvasElement>"u")return e.src;let n;if(e instanceof HTMLCanvasElement)n=e;else{bs===void 0&&(bs=Fo("canvas")),bs.width=e.width,bs.height=e.height;let r=bs.getContext("2d");e instanceof ImageData?r.putImageData(e,0,0):r.drawImage(e,0,0,e.width,e.height),n=bs}return n.toDataURL(t)}static sRGBToLinear(e){if(typeof HTMLImageElement<"u"&&e instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&e instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&e instanceof ImageBitmap){let t=Fo("canvas");t.width=e.width,t.height=e.height;let n=t.getContext("2d");n.drawImage(e,0,0,e.width,e.height);let r=n.getImageData(0,0,e.width,e.height),s=r.data;for(let c=0;c<s.length;c++)s[c]=tr(s[c]/255)*255;return n.putImageData(r,0,0),t}else if(e.data){let t=e.data.slice(0);for(let n=0;n<t.length;n++)t instanceof Uint8Array||t instanceof Uint8ClampedArray?t[n]=Math.floor(tr(t[n]/255)*255):t[n]=tr(t[n]);return{data:t,width:e.width,height:e.height}}else return console.warn("THREE.ImageUtils.sRGBToLinear(): Unsupported image type. No color space conversion applied."),e}},ax=0,Bs=class{constructor(e=null){this.isSource=!0,Object.defineProperty(this,"id",{value:ax++}),this.uuid=ca(),this.data=e,this.dataReady=!0,this.version=0}getSize(e){let t=this.data;return typeof HTMLVideoElement<"u"&&t instanceof HTMLVideoElement?e.set(t.videoWidth,t.videoHeight,0):t instanceof VideoFrame?e.set(t.displayHeight,t.displayWidth,0):t!==null?e.set(t.width,t.height,t.depth||0):e.set(0,0,0),e}set needsUpdate(e){e===!0&&this.version++}toJSON(e){let t=e===void 0||typeof e=="string";if(!t&&e.images[this.uuid]!==void 0)return e.images[this.uuid];let n={uuid:this.uuid,url:""},r=this.data;if(r!==null){let s;if(Array.isArray(r)){s=[];for(let c=0,l=r.length;c<l;c++)r[c].isDataTexture?s.push(Oh(r[c].image)):s.push(Oh(r[c]))}else s=Oh(r);n.url=s}return t||(e.images[this.uuid]=n),n}};function Oh(i){return typeof HTMLImageElement<"u"&&i instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&i instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&i instanceof ImageBitmap?xc.getDataURL(i):i.data?{data:Array.from(i.data),width:i.width,height:i.height,type:i.data.constructor.name}:(console.warn("THREE.Texture: Unable to serialize Texture."),{})}var cx=0,kh=new K,bn=class i extends nr{constructor(e=i.DEFAULT_IMAGE,t=i.DEFAULT_MAPPING,n=xr,r=xr,s=Bn,c=ki,l=Rn,u=pi,h=i.DEFAULT_ANISOTROPY,p=or){super(),this.isTexture=!0,Object.defineProperty(this,"id",{value:cx++}),this.uuid=ca(),this.name="",this.source=new Bs(e),this.mipmaps=[],this.mapping=t,this.channel=0,this.wrapS=n,this.wrapT=r,this.magFilter=s,this.minFilter=c,this.anisotropy=h,this.format=l,this.internalFormat=null,this.type=u,this.offset=new dt(0,0),this.repeat=new dt(1,1),this.center=new dt(0,0),this.rotation=0,this.matrixAutoUpdate=!0,this.matrix=new ft,this.generateMipmaps=!0,this.premultiplyAlpha=!1,this.flipY=!0,this.unpackAlignment=4,this.colorSpace=p,this.userData={},this.updateRanges=[],this.version=0,this.onUpdate=null,this.renderTarget=null,this.isRenderTargetTexture=!1,this.isArrayTexture=!!(e&&e.depth&&e.depth>1),this.pmremVersion=0}get width(){return this.source.getSize(kh).x}get height(){return this.source.getSize(kh).y}get depth(){return this.source.getSize(kh).z}get image(){return this.source.data}set image(e=null){this.source.data=e}updateMatrix(){this.matrix.setUvTransform(this.offset.x,this.offset.y,this.repeat.x,this.repeat.y,this.rotation,this.center.x,this.center.y)}addUpdateRange(e,t){this.updateRanges.push({start:e,count:t})}clearUpdateRanges(){this.updateRanges.length=0}clone(){return new this.constructor().copy(this)}copy(e){return this.name=e.name,this.source=e.source,this.mipmaps=e.mipmaps.slice(0),this.mapping=e.mapping,this.channel=e.channel,this.wrapS=e.wrapS,this.wrapT=e.wrapT,this.magFilter=e.magFilter,this.minFilter=e.minFilter,this.anisotropy=e.anisotropy,this.format=e.format,this.internalFormat=e.internalFormat,this.type=e.type,this.offset.copy(e.offset),this.repeat.copy(e.repeat),this.center.copy(e.center),this.rotation=e.rotation,this.matrixAutoUpdate=e.matrixAutoUpdate,this.matrix.copy(e.matrix),this.generateMipmaps=e.generateMipmaps,this.premultiplyAlpha=e.premultiplyAlpha,this.flipY=e.flipY,this.unpackAlignment=e.unpackAlignment,this.colorSpace=e.colorSpace,this.renderTarget=e.renderTarget,this.isRenderTargetTexture=e.isRenderTargetTexture,this.isArrayTexture=e.isArrayTexture,this.userData=JSON.parse(JSON.stringify(e.userData)),this.needsUpdate=!0,this}setValues(e){for(let t in e){let n=e[t];if(n===void 0){console.warn(`THREE.Texture.setValues(): parameter '${t}' has value of undefined.`);continue}let r=this[t];if(r===void 0){console.warn(`THREE.Texture.setValues(): property '${t}' does not exist.`);continue}r&&n&&r.isVector2&&n.isVector2||r&&n&&r.isVector3&&n.isVector3||r&&n&&r.isMatrix3&&n.isMatrix3?r.copy(n):this[t]=n}}toJSON(e){let t=e===void 0||typeof e=="string";if(!t&&e.textures[this.uuid]!==void 0)return e.textures[this.uuid];let n={metadata:{version:4.7,type:"Texture",generator:"Texture.toJSON"},uuid:this.uuid,name:this.name,image:this.source.toJSON(e).uuid,mapping:this.mapping,channel:this.channel,repeat:[this.repeat.x,this.repeat.y],offset:[this.offset.x,this.offset.y],center:[this.center.x,this.center.y],rotation:this.rotation,wrap:[this.wrapS,this.wrapT],format:this.format,internalFormat:this.internalFormat,type:this.type,colorSpace:this.colorSpace,minFilter:this.minFilter,magFilter:this.magFilter,anisotropy:this.anisotropy,flipY:this.flipY,generateMipmaps:this.generateMipmaps,premultiplyAlpha:this.premultiplyAlpha,unpackAlignment:this.unpackAlignment};return Object.keys(this.userData).length>0&&(n.userData=this.userData),t||(e.textures[this.uuid]=n),n}dispose(){this.dispatchEvent({type:"dispose"})}transformUv(e){if(this.mapping!==Eu)return e;if(e.applyMatrix3(this.matrix),e.x<0||e.x>1)switch(this.wrapS){case Ns:e.x=e.x-Math.floor(e.x);break;case xr:e.x=e.x<0?0:1;break;case _c:Math.abs(Math.floor(e.x)%2)===1?e.x=Math.ceil(e.x)-e.x:e.x=e.x-Math.floor(e.x);break}if(e.y<0||e.y>1)switch(this.wrapT){case Ns:e.y=e.y-Math.floor(e.y);break;case xr:e.y=e.y<0?0:1;break;case _c:Math.abs(Math.floor(e.y)%2)===1?e.y=Math.ceil(e.y)-e.y:e.y=e.y-Math.floor(e.y);break}return this.flipY&&(e.y=1-e.y),e}set needsUpdate(e){e===!0&&(this.version++,this.source.needsUpdate=!0)}set needsPMREMUpdate(e){e===!0&&this.pmremVersion++}};bn.DEFAULT_IMAGE=null;bn.DEFAULT_MAPPING=Eu;bn.DEFAULT_ANISOTROPY=1;var Pt=class i{constructor(e=0,t=0,n=0,r=1){i.prototype.isVector4=!0,this.x=e,this.y=t,this.z=n,this.w=r}get width(){return this.z}set width(e){this.z=e}get height(){return this.w}set height(e){this.w=e}set(e,t,n,r){return this.x=e,this.y=t,this.z=n,this.w=r,this}setScalar(e){return this.x=e,this.y=e,this.z=e,this.w=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setZ(e){return this.z=e,this}setW(e){return this.w=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;case 2:this.z=t;break;case 3:this.w=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;case 2:return this.z;case 3:return this.w;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y,this.z,this.w)}copy(e){return this.x=e.x,this.y=e.y,this.z=e.z,this.w=e.w!==void 0?e.w:1,this}add(e){return this.x+=e.x,this.y+=e.y,this.z+=e.z,this.w+=e.w,this}addScalar(e){return this.x+=e,this.y+=e,this.z+=e,this.w+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this.z=e.z+t.z,this.w=e.w+t.w,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this.z+=e.z*t,this.w+=e.w*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this.z-=e.z,this.w-=e.w,this}subScalar(e){return this.x-=e,this.y-=e,this.z-=e,this.w-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this.z=e.z-t.z,this.w=e.w-t.w,this}multiply(e){return this.x*=e.x,this.y*=e.y,this.z*=e.z,this.w*=e.w,this}multiplyScalar(e){return this.x*=e,this.y*=e,this.z*=e,this.w*=e,this}applyMatrix4(e){let t=this.x,n=this.y,r=this.z,s=this.w,c=e.elements;return this.x=c[0]*t+c[4]*n+c[8]*r+c[12]*s,this.y=c[1]*t+c[5]*n+c[9]*r+c[13]*s,this.z=c[2]*t+c[6]*n+c[10]*r+c[14]*s,this.w=c[3]*t+c[7]*n+c[11]*r+c[15]*s,this}divide(e){return this.x/=e.x,this.y/=e.y,this.z/=e.z,this.w/=e.w,this}divideScalar(e){return this.multiplyScalar(1/e)}setAxisAngleFromQuaternion(e){this.w=2*Math.acos(e.w);let t=Math.sqrt(1-e.w*e.w);return t<1e-4?(this.x=1,this.y=0,this.z=0):(this.x=e.x/t,this.y=e.y/t,this.z=e.z/t),this}setAxisAngleFromRotationMatrix(e){let t,n,r,s,u=e.elements,h=u[0],p=u[4],f=u[8],m=u[1],g=u[5],x=u[9],b=u[2],y=u[6],v=u[10];if(Math.abs(p-m)<.01&&Math.abs(f-b)<.01&&Math.abs(x-y)<.01){if(Math.abs(p+m)<.1&&Math.abs(f+b)<.1&&Math.abs(x+y)<.1&&Math.abs(h+g+v-3)<.1)return this.set(1,0,0,0),this;t=Math.PI;let w=(h+1)/2,M=(g+1)/2,R=(v+1)/2,C=(p+m)/4,O=(f+b)/4,F=(x+y)/4;return w>M&&w>R?w<.01?(n=0,r=.707106781,s=.707106781):(n=Math.sqrt(w),r=C/n,s=O/n):M>R?M<.01?(n=.707106781,r=0,s=.707106781):(r=Math.sqrt(M),n=C/r,s=F/r):R<.01?(n=.707106781,r=.707106781,s=0):(s=Math.sqrt(R),n=O/s,r=F/s),this.set(n,r,s,t),this}let T=Math.sqrt((y-x)*(y-x)+(f-b)*(f-b)+(m-p)*(m-p));return Math.abs(T)<.001&&(T=1),this.x=(y-x)/T,this.y=(f-b)/T,this.z=(m-p)/T,this.w=Math.acos((h+g+v-1)/2),this}setFromMatrixPosition(e){let t=e.elements;return this.x=t[12],this.y=t[13],this.z=t[14],this.w=t[15],this}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this.z=Math.min(this.z,e.z),this.w=Math.min(this.w,e.w),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this.z=Math.max(this.z,e.z),this.w=Math.max(this.w,e.w),this}clamp(e,t){return this.x=St(this.x,e.x,t.x),this.y=St(this.y,e.y,t.y),this.z=St(this.z,e.z,t.z),this.w=St(this.w,e.w,t.w),this}clampScalar(e,t){return this.x=St(this.x,e,t),this.y=St(this.y,e,t),this.z=St(this.z,e,t),this.w=St(this.w,e,t),this}clampLength(e,t){let n=this.length();return this.divideScalar(n||1).multiplyScalar(St(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this.w=Math.floor(this.w),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this.w=Math.ceil(this.w),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this.w=Math.round(this.w),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this.w=Math.trunc(this.w),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this.w=-this.w,this}dot(e){return this.x*e.x+this.y*e.y+this.z*e.z+this.w*e.w}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)+Math.abs(this.w)}normalize(){return this.divideScalar(this.length()||1)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this.z+=(e.z-this.z)*t,this.w+=(e.w-this.w)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this.z=e.z+(t.z-e.z)*n,this.w=e.w+(t.w-e.w)*n,this}equals(e){return e.x===this.x&&e.y===this.y&&e.z===this.z&&e.w===this.w}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this.z=e[t+2],this.w=e[t+3],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e[t+2]=this.z,e[t+3]=this.w,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this.z=e.getZ(t),this.w=e.getW(t),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this.w=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z,yield this.w}},Sc=class extends nr{constructor(e=1,t=1,n={}){super(),n=Object.assign({generateMipmaps:!1,internalFormat:null,minFilter:Bn,depthBuffer:!0,stencilBuffer:!1,resolveDepthBuffer:!0,resolveStencilBuffer:!0,depthTexture:null,samples:0,count:1,depth:1,multiview:!1},n),this.isRenderTarget=!0,this.width=e,this.height=t,this.depth=n.depth,this.scissor=new Pt(0,0,e,t),this.scissorTest=!1,this.viewport=new Pt(0,0,e,t);let r={width:e,height:t,depth:n.depth},s=new bn(r);this.textures=[];let c=n.count;for(let l=0;l<c;l++)this.textures[l]=s.clone(),this.textures[l].isRenderTargetTexture=!0,this.textures[l].renderTarget=this;this._setTextureOptions(n),this.depthBuffer=n.depthBuffer,this.stencilBuffer=n.stencilBuffer,this.resolveDepthBuffer=n.resolveDepthBuffer,this.resolveStencilBuffer=n.resolveStencilBuffer,this._depthTexture=null,this.depthTexture=n.depthTexture,this.samples=n.samples,this.multiview=n.multiview}_setTextureOptions(e={}){let t={minFilter:Bn,generateMipmaps:!1,flipY:!1,internalFormat:null};e.mapping!==void 0&&(t.mapping=e.mapping),e.wrapS!==void 0&&(t.wrapS=e.wrapS),e.wrapT!==void 0&&(t.wrapT=e.wrapT),e.wrapR!==void 0&&(t.wrapR=e.wrapR),e.magFilter!==void 0&&(t.magFilter=e.magFilter),e.minFilter!==void 0&&(t.minFilter=e.minFilter),e.format!==void 0&&(t.format=e.format),e.type!==void 0&&(t.type=e.type),e.anisotropy!==void 0&&(t.anisotropy=e.anisotropy),e.colorSpace!==void 0&&(t.colorSpace=e.colorSpace),e.flipY!==void 0&&(t.flipY=e.flipY),e.generateMipmaps!==void 0&&(t.generateMipmaps=e.generateMipmaps),e.internalFormat!==void 0&&(t.internalFormat=e.internalFormat);for(let n=0;n<this.textures.length;n++)this.textures[n].setValues(t)}get texture(){return this.textures[0]}set texture(e){this.textures[0]=e}set depthTexture(e){this._depthTexture!==null&&(this._depthTexture.renderTarget=null),e!==null&&(e.renderTarget=this),this._depthTexture=e}get depthTexture(){return this._depthTexture}setSize(e,t,n=1){if(this.width!==e||this.height!==t||this.depth!==n){this.width=e,this.height=t,this.depth=n;for(let r=0,s=this.textures.length;r<s;r++)this.textures[r].image.width=e,this.textures[r].image.height=t,this.textures[r].image.depth=n,this.textures[r].isArrayTexture=this.textures[r].image.depth>1;this.dispose()}this.viewport.set(0,0,e,t),this.scissor.set(0,0,e,t)}clone(){return new this.constructor().copy(this)}copy(e){this.width=e.width,this.height=e.height,this.depth=e.depth,this.scissor.copy(e.scissor),this.scissorTest=e.scissorTest,this.viewport.copy(e.viewport),this.textures.length=0;for(let t=0,n=e.textures.length;t<n;t++){this.textures[t]=e.textures[t].clone(),this.textures[t].isRenderTargetTexture=!0,this.textures[t].renderTarget=this;let r=Object.assign({},e.textures[t].image);this.textures[t].source=new Bs(r)}return this.depthBuffer=e.depthBuffer,this.stencilBuffer=e.stencilBuffer,this.resolveDepthBuffer=e.resolveDepthBuffer,this.resolveStencilBuffer=e.resolveStencilBuffer,e.depthTexture!==null&&(this.depthTexture=e.depthTexture.clone()),this.samples=e.samples,this}dispose(){this.dispatchEvent({type:"dispose"})}},Li=class extends Sc{constructor(e=1,t=1,n={}){super(e,t,n),this.isWebGLRenderTarget=!0}},Lo=class extends bn{constructor(e=null,t=1,n=1,r=1){super(null),this.isDataArrayTexture=!0,this.image={data:e,width:t,height:n,depth:r},this.magFilter=Cn,this.minFilter=Cn,this.wrapR=xr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1,this.layerUpdates=new Set}addLayerUpdate(e){this.layerUpdates.add(e)}clearLayerUpdates(){this.layerUpdates.clear()}};var bc=class extends bn{constructor(e=null,t=1,n=1,r=1){super(null),this.isData3DTexture=!0,this.image={data:e,width:t,height:n,depth:r},this.magFilter=Cn,this.minFilter=Cn,this.wrapR=xr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var Ui=class{constructor(e=new K(1/0,1/0,1/0),t=new K(-1/0,-1/0,-1/0)){this.isBox3=!0,this.min=e,this.max=t}set(e,t){return this.min.copy(e),this.max.copy(t),this}setFromArray(e){this.makeEmpty();for(let t=0,n=e.length;t<n;t+=3)this.expandByPoint(si.fromArray(e,t));return this}setFromBufferAttribute(e){this.makeEmpty();for(let t=0,n=e.count;t<n;t++)this.expandByPoint(si.fromBufferAttribute(e,t));return this}setFromPoints(e){this.makeEmpty();for(let t=0,n=e.length;t<n;t++)this.expandByPoint(e[t]);return this}setFromCenterAndSize(e,t){let n=si.copy(t).multiplyScalar(.5);return this.min.copy(e).sub(n),this.max.copy(e).add(n),this}setFromObject(e,t=!1){return this.makeEmpty(),this.expandByObject(e,t)}clone(){return new this.constructor().copy(this)}copy(e){return this.min.copy(e.min),this.max.copy(e.max),this}makeEmpty(){return this.min.x=this.min.y=this.min.z=1/0,this.max.x=this.max.y=this.max.z=-1/0,this}isEmpty(){return this.max.x<this.min.x||this.max.y<this.min.y||this.max.z<this.min.z}getCenter(e){return this.isEmpty()?e.set(0,0,0):e.addVectors(this.min,this.max).multiplyScalar(.5)}getSize(e){return this.isEmpty()?e.set(0,0,0):e.subVectors(this.max,this.min)}expandByPoint(e){return this.min.min(e),this.max.max(e),this}expandByVector(e){return this.min.sub(e),this.max.add(e),this}expandByScalar(e){return this.min.addScalar(-e),this.max.addScalar(e),this}expandByObject(e,t=!1){e.updateWorldMatrix(!1,!1);let n=e.geometry;if(n!==void 0){let s=n.getAttribute("position");if(t===!0&&s!==void 0&&e.isInstancedMesh!==!0)for(let c=0,l=s.count;c<l;c++)e.isMesh===!0?e.getVertexPosition(c,si):si.fromBufferAttribute(s,c),si.applyMatrix4(e.matrixWorld),this.expandByPoint(si);else e.boundingBox!==void 0?(e.boundingBox===null&&e.computeBoundingBox(),$a.copy(e.boundingBox)):(n.boundingBox===null&&n.computeBoundingBox(),$a.copy(n.boundingBox)),$a.applyMatrix4(e.matrixWorld),this.union($a)}let r=e.children;for(let s=0,c=r.length;s<c;s++)this.expandByObject(r[s],t);return this}containsPoint(e){return e.x>=this.min.x&&e.x<=this.max.x&&e.y>=this.min.y&&e.y<=this.max.y&&e.z>=this.min.z&&e.z<=this.max.z}containsBox(e){return this.min.x<=e.min.x&&e.max.x<=this.max.x&&this.min.y<=e.min.y&&e.max.y<=this.max.y&&this.min.z<=e.min.z&&e.max.z<=this.max.z}getParameter(e,t){return t.set((e.x-this.min.x)/(this.max.x-this.min.x),(e.y-this.min.y)/(this.max.y-this.min.y),(e.z-this.min.z)/(this.max.z-this.min.z))}intersectsBox(e){return e.max.x>=this.min.x&&e.min.x<=this.max.x&&e.max.y>=this.min.y&&e.min.y<=this.max.y&&e.max.z>=this.min.z&&e.min.z<=this.max.z}intersectsSphere(e){return this.clampPoint(e.center,si),si.distanceToSquared(e.center)<=e.radius*e.radius}intersectsPlane(e){let t,n;return e.normal.x>0?(t=e.normal.x*this.min.x,n=e.normal.x*this.max.x):(t=e.normal.x*this.max.x,n=e.normal.x*this.min.x),e.normal.y>0?(t+=e.normal.y*this.min.y,n+=e.normal.y*this.max.y):(t+=e.normal.y*this.max.y,n+=e.normal.y*this.min.y),e.normal.z>0?(t+=e.normal.z*this.min.z,n+=e.normal.z*this.max.z):(t+=e.normal.z*this.max.z,n+=e.normal.z*this.min.z),t<=-e.constant&&n>=-e.constant}intersectsTriangle(e){if(this.isEmpty())return!1;this.getCenter(Mo),Ya.subVectors(this.max,Mo),Ms.subVectors(e.a,Mo),ws.subVectors(e.b,Mo),Es.subVectors(e.c,Mo),dr.subVectors(ws,Ms),pr.subVectors(Es,ws),Vr.subVectors(Ms,Es);let t=[0,-dr.z,dr.y,0,-pr.z,pr.y,0,-Vr.z,Vr.y,dr.z,0,-dr.x,pr.z,0,-pr.x,Vr.z,0,-Vr.x,-dr.y,dr.x,0,-pr.y,pr.x,0,-Vr.y,Vr.x,0];return!Bh(t,Ms,ws,Es,Ya)||(t=[1,0,0,0,1,0,0,0,1],!Bh(t,Ms,ws,Es,Ya))?!1:(Za.crossVectors(dr,pr),t=[Za.x,Za.y,Za.z],Bh(t,Ms,ws,Es,Ya))}clampPoint(e,t){return t.copy(e).clamp(this.min,this.max)}distanceToPoint(e){return this.clampPoint(e,si).distanceTo(e)}getBoundingSphere(e){return this.isEmpty()?e.makeEmpty():(this.getCenter(e.center),e.radius=this.getSize(si).length()*.5),e}intersect(e){return this.min.max(e.min),this.max.min(e.max),this.isEmpty()&&this.makeEmpty(),this}union(e){return this.min.min(e.min),this.max.max(e.max),this}applyMatrix4(e){return this.isEmpty()?this:(Ji[0].set(this.min.x,this.min.y,this.min.z).applyMatrix4(e),Ji[1].set(this.min.x,this.min.y,this.max.z).applyMatrix4(e),Ji[2].set(this.min.x,this.max.y,this.min.z).applyMatrix4(e),Ji[3].set(this.min.x,this.max.y,this.max.z).applyMatrix4(e),Ji[4].set(this.max.x,this.min.y,this.min.z).applyMatrix4(e),Ji[5].set(this.max.x,this.min.y,this.max.z).applyMatrix4(e),Ji[6].set(this.max.x,this.max.y,this.min.z).applyMatrix4(e),Ji[7].set(this.max.x,this.max.y,this.max.z).applyMatrix4(e),this.setFromPoints(Ji),this)}translate(e){return this.min.add(e),this.max.add(e),this}equals(e){return e.min.equals(this.min)&&e.max.equals(this.max)}toJSON(){return{min:this.min.toArray(),max:this.max.toArray()}}fromJSON(e){return this.min.fromArray(e.min),this.max.fromArray(e.max),this}},Ji=[new K,new K,new K,new K,new K,new K,new K,new K],si=new K,$a=new Ui,Ms=new K,ws=new K,Es=new K,dr=new K,pr=new K,Vr=new K,Mo=new K,Ya=new K,Za=new K,Hr=new K;function Bh(i,e,t,n,r){for(let s=0,c=i.length-3;s<=c;s+=3){Hr.fromArray(i,s);let l=r.x*Math.abs(Hr.x)+r.y*Math.abs(Hr.y)+r.z*Math.abs(Hr.z),u=e.dot(Hr),h=t.dot(Hr),p=n.dot(Hr);if(Math.max(-Math.max(u,h,p),Math.min(u,h,p))>l)return!1}return!0}var lx=new Ui,wo=new K,zh=new K,ir=class{constructor(e=new K,t=-1){this.isSphere=!0,this.center=e,this.radius=t}set(e,t){return this.center.copy(e),this.radius=t,this}setFromPoints(e,t){let n=this.center;t!==void 0?n.copy(t):lx.setFromPoints(e).getCenter(n);let r=0;for(let s=0,c=e.length;s<c;s++)r=Math.max(r,n.distanceToSquared(e[s]));return this.radius=Math.sqrt(r),this}copy(e){return this.center.copy(e.center),this.radius=e.radius,this}isEmpty(){return this.radius<0}makeEmpty(){return this.center.set(0,0,0),this.radius=-1,this}containsPoint(e){return e.distanceToSquared(this.center)<=this.radius*this.radius}distanceToPoint(e){return e.distanceTo(this.center)-this.radius}intersectsSphere(e){let t=this.radius+e.radius;return e.center.distanceToSquared(this.center)<=t*t}intersectsBox(e){return e.intersectsSphere(this)}intersectsPlane(e){return Math.abs(e.distanceToPoint(this.center))<=this.radius}clampPoint(e,t){let n=this.center.distanceToSquared(e);return t.copy(e),n>this.radius*this.radius&&(t.sub(this.center).normalize(),t.multiplyScalar(this.radius).add(this.center)),t}getBoundingBox(e){return this.isEmpty()?(e.makeEmpty(),e):(e.set(this.center,this.center),e.expandByScalar(this.radius),e)}applyMatrix4(e){return this.center.applyMatrix4(e),this.radius=this.radius*e.getMaxScaleOnAxis(),this}translate(e){return this.center.add(e),this}expandByPoint(e){if(this.isEmpty())return this.center.copy(e),this.radius=0,this;wo.subVectors(e,this.center);let t=wo.lengthSq();if(t>this.radius*this.radius){let n=Math.sqrt(t),r=(n-this.radius)*.5;this.center.addScaledVector(wo,r/n),this.radius+=r}return this}union(e){return e.isEmpty()?this:this.isEmpty()?(this.copy(e),this):(this.center.equals(e.center)===!0?this.radius=Math.max(this.radius,e.radius):(zh.subVectors(e.center,this.center).setLength(e.radius),this.expandByPoint(wo.copy(e.center).add(zh)),this.expandByPoint(wo.copy(e.center).sub(zh))),this)}equals(e){return e.center.equals(this.center)&&e.radius===this.radius}clone(){return new this.constructor().copy(this)}toJSON(){return{radius:this.radius,center:this.center.toArray()}}fromJSON(e){return this.radius=e.radius,this.center.fromArray(e.center),this}},ji=new K,Vh=new K,Ja=new K,mr=new K,Hh=new K,ja=new K,Gh=new K,Uo=class{constructor(e=new K,t=new K(0,0,-1)){this.origin=e,this.direction=t}set(e,t){return this.origin.copy(e),this.direction.copy(t),this}copy(e){return this.origin.copy(e.origin),this.direction.copy(e.direction),this}at(e,t){return t.copy(this.origin).addScaledVector(this.direction,e)}lookAt(e){return this.direction.copy(e).sub(this.origin).normalize(),this}recast(e){return this.origin.copy(this.at(e,ji)),this}closestPointToPoint(e,t){t.subVectors(e,this.origin);let n=t.dot(this.direction);return n<0?t.copy(this.origin):t.copy(this.origin).addScaledVector(this.direction,n)}distanceToPoint(e){return Math.sqrt(this.distanceSqToPoint(e))}distanceSqToPoint(e){let t=ji.subVectors(e,this.origin).dot(this.direction);return t<0?this.origin.distanceToSquared(e):(ji.copy(this.origin).addScaledVector(this.direction,t),ji.distanceToSquared(e))}distanceSqToSegment(e,t,n,r){Vh.copy(e).add(t).multiplyScalar(.5),Ja.copy(t).sub(e).normalize(),mr.copy(this.origin).sub(Vh);let s=e.distanceTo(t)*.5,c=-this.direction.dot(Ja),l=mr.dot(this.direction),u=-mr.dot(Ja),h=mr.lengthSq(),p=Math.abs(1-c*c),f,m,g,x;if(p>0)if(f=c*u-l,m=c*l-u,x=s*p,f>=0)if(m>=-x)if(m<=x){let b=1/p;f*=b,m*=b,g=f*(f+c*m+2*l)+m*(c*f+m+2*u)+h}else m=s,f=Math.max(0,-(c*m+l)),g=-f*f+m*(m+2*u)+h;else m=-s,f=Math.max(0,-(c*m+l)),g=-f*f+m*(m+2*u)+h;else m<=-x?(f=Math.max(0,-(-c*s+l)),m=f>0?-s:Math.min(Math.max(-s,-u),s),g=-f*f+m*(m+2*u)+h):m<=x?(f=0,m=Math.min(Math.max(-s,-u),s),g=m*(m+2*u)+h):(f=Math.max(0,-(c*s+l)),m=f>0?s:Math.min(Math.max(-s,-u),s),g=-f*f+m*(m+2*u)+h);else m=c>0?-s:s,f=Math.max(0,-(c*m+l)),g=-f*f+m*(m+2*u)+h;return n&&n.copy(this.origin).addScaledVector(this.direction,f),r&&r.copy(Vh).addScaledVector(Ja,m),g}intersectSphere(e,t){ji.subVectors(e.center,this.origin);let n=ji.dot(this.direction),r=ji.dot(ji)-n*n,s=e.radius*e.radius;if(r>s)return null;let c=Math.sqrt(s-r),l=n-c,u=n+c;return u<0?null:l<0?this.at(u,t):this.at(l,t)}intersectsSphere(e){return e.radius<0?!1:this.distanceSqToPoint(e.center)<=e.radius*e.radius}distanceToPlane(e){let t=e.normal.dot(this.direction);if(t===0)return e.distanceToPoint(this.origin)===0?0:null;let n=-(this.origin.dot(e.normal)+e.constant)/t;return n>=0?n:null}intersectPlane(e,t){let n=this.distanceToPlane(e);return n===null?null:this.at(n,t)}intersectsPlane(e){let t=e.distanceToPoint(this.origin);return t===0||e.normal.dot(this.direction)*t<0}intersectBox(e,t){let n,r,s,c,l,u,h=1/this.direction.x,p=1/this.direction.y,f=1/this.direction.z,m=this.origin;return h>=0?(n=(e.min.x-m.x)*h,r=(e.max.x-m.x)*h):(n=(e.max.x-m.x)*h,r=(e.min.x-m.x)*h),p>=0?(s=(e.min.y-m.y)*p,c=(e.max.y-m.y)*p):(s=(e.max.y-m.y)*p,c=(e.min.y-m.y)*p),n>c||s>r||((s>n||isNaN(n))&&(n=s),(c<r||isNaN(r))&&(r=c),f>=0?(l=(e.min.z-m.z)*f,u=(e.max.z-m.z)*f):(l=(e.max.z-m.z)*f,u=(e.min.z-m.z)*f),n>u||l>r)||((l>n||n!==n)&&(n=l),(u<r||r!==r)&&(r=u),r<0)?null:this.at(n>=0?n:r,t)}intersectsBox(e){return this.intersectBox(e,ji)!==null}intersectTriangle(e,t,n,r,s){Hh.subVectors(t,e),ja.subVectors(n,e),Gh.crossVectors(Hh,ja);let c=this.direction.dot(Gh),l;if(c>0){if(r)return null;l=1}else if(c<0)l=-1,c=-c;else return null;mr.subVectors(this.origin,e);let u=l*this.direction.dot(ja.crossVectors(mr,ja));if(u<0)return null;let h=l*this.direction.dot(Hh.cross(mr));if(h<0||u+h>c)return null;let p=-l*mr.dot(Gh);return p<0?null:this.at(p/c,s)}applyMatrix4(e){return this.origin.applyMatrix4(e),this.direction.transformDirection(e),this}equals(e){return e.origin.equals(this.origin)&&e.direction.equals(this.direction)}clone(){return new this.constructor().copy(this)}},Dt=class i{constructor(e,t,n,r,s,c,l,u,h,p,f,m,g,x,b,y){i.prototype.isMatrix4=!0,this.elements=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],e!==void 0&&this.set(e,t,n,r,s,c,l,u,h,p,f,m,g,x,b,y)}set(e,t,n,r,s,c,l,u,h,p,f,m,g,x,b,y){let v=this.elements;return v[0]=e,v[4]=t,v[8]=n,v[12]=r,v[1]=s,v[5]=c,v[9]=l,v[13]=u,v[2]=h,v[6]=p,v[10]=f,v[14]=m,v[3]=g,v[7]=x,v[11]=b,v[15]=y,this}identity(){return this.set(1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1),this}clone(){return new i().fromArray(this.elements)}copy(e){let t=this.elements,n=e.elements;return t[0]=n[0],t[1]=n[1],t[2]=n[2],t[3]=n[3],t[4]=n[4],t[5]=n[5],t[6]=n[6],t[7]=n[7],t[8]=n[8],t[9]=n[9],t[10]=n[10],t[11]=n[11],t[12]=n[12],t[13]=n[13],t[14]=n[14],t[15]=n[15],this}copyPosition(e){let t=this.elements,n=e.elements;return t[12]=n[12],t[13]=n[13],t[14]=n[14],this}setFromMatrix3(e){let t=e.elements;return this.set(t[0],t[3],t[6],0,t[1],t[4],t[7],0,t[2],t[5],t[8],0,0,0,0,1),this}extractBasis(e,t,n){return e.setFromMatrixColumn(this,0),t.setFromMatrixColumn(this,1),n.setFromMatrixColumn(this,2),this}makeBasis(e,t,n){return this.set(e.x,t.x,n.x,0,e.y,t.y,n.y,0,e.z,t.z,n.z,0,0,0,0,1),this}extractRotation(e){let t=this.elements,n=e.elements,r=1/Ts.setFromMatrixColumn(e,0).length(),s=1/Ts.setFromMatrixColumn(e,1).length(),c=1/Ts.setFromMatrixColumn(e,2).length();return t[0]=n[0]*r,t[1]=n[1]*r,t[2]=n[2]*r,t[3]=0,t[4]=n[4]*s,t[5]=n[5]*s,t[6]=n[6]*s,t[7]=0,t[8]=n[8]*c,t[9]=n[9]*c,t[10]=n[10]*c,t[11]=0,t[12]=0,t[13]=0,t[14]=0,t[15]=1,this}makeRotationFromEuler(e){let t=this.elements,n=e.x,r=e.y,s=e.z,c=Math.cos(n),l=Math.sin(n),u=Math.cos(r),h=Math.sin(r),p=Math.cos(s),f=Math.sin(s);if(e.order==="XYZ"){let m=c*p,g=c*f,x=l*p,b=l*f;t[0]=u*p,t[4]=-u*f,t[8]=h,t[1]=g+x*h,t[5]=m-b*h,t[9]=-l*u,t[2]=b-m*h,t[6]=x+g*h,t[10]=c*u}else if(e.order==="YXZ"){let m=u*p,g=u*f,x=h*p,b=h*f;t[0]=m+b*l,t[4]=x*l-g,t[8]=c*h,t[1]=c*f,t[5]=c*p,t[9]=-l,t[2]=g*l-x,t[6]=b+m*l,t[10]=c*u}else if(e.order==="ZXY"){let m=u*p,g=u*f,x=h*p,b=h*f;t[0]=m-b*l,t[4]=-c*f,t[8]=x+g*l,t[1]=g+x*l,t[5]=c*p,t[9]=b-m*l,t[2]=-c*h,t[6]=l,t[10]=c*u}else if(e.order==="ZYX"){let m=c*p,g=c*f,x=l*p,b=l*f;t[0]=u*p,t[4]=x*h-g,t[8]=m*h+b,t[1]=u*f,t[5]=b*h+m,t[9]=g*h-x,t[2]=-h,t[6]=l*u,t[10]=c*u}else if(e.order==="YZX"){let m=c*u,g=c*h,x=l*u,b=l*h;t[0]=u*p,t[4]=b-m*f,t[8]=x*f+g,t[1]=f,t[5]=c*p,t[9]=-l*p,t[2]=-h*p,t[6]=g*f+x,t[10]=m-b*f}else if(e.order==="XZY"){let m=c*u,g=c*h,x=l*u,b=l*h;t[0]=u*p,t[4]=-f,t[8]=h*p,t[1]=m*f+b,t[5]=c*p,t[9]=g*f-x,t[2]=x*f-g,t[6]=l*p,t[10]=b*f+m}return t[3]=0,t[7]=0,t[11]=0,t[12]=0,t[13]=0,t[14]=0,t[15]=1,this}makeRotationFromQuaternion(e){return this.compose(hx,e,ux)}lookAt(e,t,n){let r=this.elements;return On.subVectors(e,t),On.lengthSq()===0&&(On.z=1),On.normalize(),gr.crossVectors(n,On),gr.lengthSq()===0&&(Math.abs(n.z)===1?On.x+=1e-4:On.z+=1e-4,On.normalize(),gr.crossVectors(n,On)),gr.normalize(),Ka.crossVectors(On,gr),r[0]=gr.x,r[4]=Ka.x,r[8]=On.x,r[1]=gr.y,r[5]=Ka.y,r[9]=On.y,r[2]=gr.z,r[6]=Ka.z,r[10]=On.z,this}multiply(e){return this.multiplyMatrices(this,e)}premultiply(e){return this.multiplyMatrices(e,this)}multiplyMatrices(e,t){let n=e.elements,r=t.elements,s=this.elements,c=n[0],l=n[4],u=n[8],h=n[12],p=n[1],f=n[5],m=n[9],g=n[13],x=n[2],b=n[6],y=n[10],v=n[14],T=n[3],w=n[7],M=n[11],R=n[15],C=r[0],O=r[4],F=r[8],P=r[12],A=r[1],B=r[5],U=r[9],H=r[13],W=r[2],Y=r[6],q=r[10],$=r[14],G=r[3],j=r[7],ie=r[11],ge=r[15];return s[0]=c*C+l*A+u*W+h*G,s[4]=c*O+l*B+u*Y+h*j,s[8]=c*F+l*U+u*q+h*ie,s[12]=c*P+l*H+u*$+h*ge,s[1]=p*C+f*A+m*W+g*G,s[5]=p*O+f*B+m*Y+g*j,s[9]=p*F+f*U+m*q+g*ie,s[13]=p*P+f*H+m*$+g*ge,s[2]=x*C+b*A+y*W+v*G,s[6]=x*O+b*B+y*Y+v*j,s[10]=x*F+b*U+y*q+v*ie,s[14]=x*P+b*H+y*$+v*ge,s[3]=T*C+w*A+M*W+R*G,s[7]=T*O+w*B+M*Y+R*j,s[11]=T*F+w*U+M*q+R*ie,s[15]=T*P+w*H+M*$+R*ge,this}multiplyScalar(e){let t=this.elements;return t[0]*=e,t[4]*=e,t[8]*=e,t[12]*=e,t[1]*=e,t[5]*=e,t[9]*=e,t[13]*=e,t[2]*=e,t[6]*=e,t[10]*=e,t[14]*=e,t[3]*=e,t[7]*=e,t[11]*=e,t[15]*=e,this}determinant(){let e=this.elements,t=e[0],n=e[4],r=e[8],s=e[12],c=e[1],l=e[5],u=e[9],h=e[13],p=e[2],f=e[6],m=e[10],g=e[14],x=e[3],b=e[7],y=e[11],v=e[15];return x*(+s*u*f-r*h*f-s*l*m+n*h*m+r*l*g-n*u*g)+b*(+t*u*g-t*h*m+s*c*m-r*c*g+r*h*p-s*u*p)+y*(+t*h*f-t*l*g-s*c*f+n*c*g+s*l*p-n*h*p)+v*(-r*l*p-t*u*f+t*l*m+r*c*f-n*c*m+n*u*p)}transpose(){let e=this.elements,t;return t=e[1],e[1]=e[4],e[4]=t,t=e[2],e[2]=e[8],e[8]=t,t=e[6],e[6]=e[9],e[9]=t,t=e[3],e[3]=e[12],e[12]=t,t=e[7],e[7]=e[13],e[13]=t,t=e[11],e[11]=e[14],e[14]=t,this}setPosition(e,t,n){let r=this.elements;return e.isVector3?(r[12]=e.x,r[13]=e.y,r[14]=e.z):(r[12]=e,r[13]=t,r[14]=n),this}invert(){let e=this.elements,t=e[0],n=e[1],r=e[2],s=e[3],c=e[4],l=e[5],u=e[6],h=e[7],p=e[8],f=e[9],m=e[10],g=e[11],x=e[12],b=e[13],y=e[14],v=e[15],T=f*y*h-b*m*h+b*u*g-l*y*g-f*u*v+l*m*v,w=x*m*h-p*y*h-x*u*g+c*y*g+p*u*v-c*m*v,M=p*b*h-x*f*h+x*l*g-c*b*g-p*l*v+c*f*v,R=x*f*u-p*b*u-x*l*m+c*b*m+p*l*y-c*f*y,C=t*T+n*w+r*M+s*R;if(C===0)return this.set(0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0);let O=1/C;return e[0]=T*O,e[1]=(b*m*s-f*y*s-b*r*g+n*y*g+f*r*v-n*m*v)*O,e[2]=(l*y*s-b*u*s+b*r*h-n*y*h-l*r*v+n*u*v)*O,e[3]=(f*u*s-l*m*s-f*r*h+n*m*h+l*r*g-n*u*g)*O,e[4]=w*O,e[5]=(p*y*s-x*m*s+x*r*g-t*y*g-p*r*v+t*m*v)*O,e[6]=(x*u*s-c*y*s-x*r*h+t*y*h+c*r*v-t*u*v)*O,e[7]=(c*m*s-p*u*s+p*r*h-t*m*h-c*r*g+t*u*g)*O,e[8]=M*O,e[9]=(x*f*s-p*b*s-x*n*g+t*b*g+p*n*v-t*f*v)*O,e[10]=(c*b*s-x*l*s+x*n*h-t*b*h-c*n*v+t*l*v)*O,e[11]=(p*l*s-c*f*s-p*n*h+t*f*h+c*n*g-t*l*g)*O,e[12]=R*O,e[13]=(p*b*r-x*f*r+x*n*m-t*b*m-p*n*y+t*f*y)*O,e[14]=(x*l*r-c*b*r-x*n*u+t*b*u+c*n*y-t*l*y)*O,e[15]=(c*f*r-p*l*r+p*n*u-t*f*u-c*n*m+t*l*m)*O,this}scale(e){let t=this.elements,n=e.x,r=e.y,s=e.z;return t[0]*=n,t[4]*=r,t[8]*=s,t[1]*=n,t[5]*=r,t[9]*=s,t[2]*=n,t[6]*=r,t[10]*=s,t[3]*=n,t[7]*=r,t[11]*=s,this}getMaxScaleOnAxis(){let e=this.elements,t=e[0]*e[0]+e[1]*e[1]+e[2]*e[2],n=e[4]*e[4]+e[5]*e[5]+e[6]*e[6],r=e[8]*e[8]+e[9]*e[9]+e[10]*e[10];return Math.sqrt(Math.max(t,n,r))}makeTranslation(e,t,n){return e.isVector3?this.set(1,0,0,e.x,0,1,0,e.y,0,0,1,e.z,0,0,0,1):this.set(1,0,0,e,0,1,0,t,0,0,1,n,0,0,0,1),this}makeRotationX(e){let t=Math.cos(e),n=Math.sin(e);return this.set(1,0,0,0,0,t,-n,0,0,n,t,0,0,0,0,1),this}makeRotationY(e){let t=Math.cos(e),n=Math.sin(e);return this.set(t,0,n,0,0,1,0,0,-n,0,t,0,0,0,0,1),this}makeRotationZ(e){let t=Math.cos(e),n=Math.sin(e);return this.set(t,-n,0,0,n,t,0,0,0,0,1,0,0,0,0,1),this}makeRotationAxis(e,t){let n=Math.cos(t),r=Math.sin(t),s=1-n,c=e.x,l=e.y,u=e.z,h=s*c,p=s*l;return this.set(h*c+n,h*l-r*u,h*u+r*l,0,h*l+r*u,p*l+n,p*u-r*c,0,h*u-r*l,p*u+r*c,s*u*u+n,0,0,0,0,1),this}makeScale(e,t,n){return this.set(e,0,0,0,0,t,0,0,0,0,n,0,0,0,0,1),this}makeShear(e,t,n,r,s,c){return this.set(1,n,s,0,e,1,c,0,t,r,1,0,0,0,0,1),this}compose(e,t,n){let r=this.elements,s=t._x,c=t._y,l=t._z,u=t._w,h=s+s,p=c+c,f=l+l,m=s*h,g=s*p,x=s*f,b=c*p,y=c*f,v=l*f,T=u*h,w=u*p,M=u*f,R=n.x,C=n.y,O=n.z;return r[0]=(1-(b+v))*R,r[1]=(g+M)*R,r[2]=(x-w)*R,r[3]=0,r[4]=(g-M)*C,r[5]=(1-(m+v))*C,r[6]=(y+T)*C,r[7]=0,r[8]=(x+w)*O,r[9]=(y-T)*O,r[10]=(1-(m+b))*O,r[11]=0,r[12]=e.x,r[13]=e.y,r[14]=e.z,r[15]=1,this}decompose(e,t,n){let r=this.elements,s=Ts.set(r[0],r[1],r[2]).length(),c=Ts.set(r[4],r[5],r[6]).length(),l=Ts.set(r[8],r[9],r[10]).length();this.determinant()<0&&(s=-s),e.x=r[12],e.y=r[13],e.z=r[14],oi.copy(this);let h=1/s,p=1/c,f=1/l;return oi.elements[0]*=h,oi.elements[1]*=h,oi.elements[2]*=h,oi.elements[4]*=p,oi.elements[5]*=p,oi.elements[6]*=p,oi.elements[8]*=f,oi.elements[9]*=f,oi.elements[10]*=f,t.setFromRotationMatrix(oi),n.x=s,n.y=c,n.z=l,this}makePerspective(e,t,n,r,s,c,l=ci,u=!1){let h=this.elements,p=2*s/(t-e),f=2*s/(n-r),m=(t+e)/(t-e),g=(n+r)/(n-r),x,b;if(u)x=s/(c-s),b=c*s/(c-s);else if(l===ci)x=-(c+s)/(c-s),b=-2*c*s/(c-s);else if(l===Do)x=-c/(c-s),b=-c*s/(c-s);else throw new Error("THREE.Matrix4.makePerspective(): Invalid coordinate system: "+l);return h[0]=p,h[4]=0,h[8]=m,h[12]=0,h[1]=0,h[5]=f,h[9]=g,h[13]=0,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=-1,h[15]=0,this}makeOrthographic(e,t,n,r,s,c,l=ci,u=!1){let h=this.elements,p=2/(t-e),f=2/(n-r),m=-(t+e)/(t-e),g=-(n+r)/(n-r),x,b;if(u)x=1/(c-s),b=c/(c-s);else if(l===ci)x=-2/(c-s),b=-(c+s)/(c-s);else if(l===Do)x=-1/(c-s),b=-s/(c-s);else throw new Error("THREE.Matrix4.makeOrthographic(): Invalid coordinate system: "+l);return h[0]=p,h[4]=0,h[8]=0,h[12]=m,h[1]=0,h[5]=f,h[9]=0,h[13]=g,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=0,h[15]=1,this}equals(e){let t=this.elements,n=e.elements;for(let r=0;r<16;r++)if(t[r]!==n[r])return!1;return!0}fromArray(e,t=0){for(let n=0;n<16;n++)this.elements[n]=e[n+t];return this}toArray(e=[],t=0){let n=this.elements;return e[t]=n[0],e[t+1]=n[1],e[t+2]=n[2],e[t+3]=n[3],e[t+4]=n[4],e[t+5]=n[5],e[t+6]=n[6],e[t+7]=n[7],e[t+8]=n[8],e[t+9]=n[9],e[t+10]=n[10],e[t+11]=n[11],e[t+12]=n[12],e[t+13]=n[13],e[t+14]=n[14],e[t+15]=n[15],e}},Ts=new K,oi=new Dt,hx=new K(0,0,0),ux=new K(1,1,1),gr=new K,Ka=new K,On=new K,jd=new Dt,Kd=new Kn,Mn=class i{constructor(e=0,t=0,n=0,r=i.DEFAULT_ORDER){this.isEuler=!0,this._x=e,this._y=t,this._z=n,this._order=r}get x(){return this._x}set x(e){this._x=e,this._onChangeCallback()}get y(){return this._y}set y(e){this._y=e,this._onChangeCallback()}get z(){return this._z}set z(e){this._z=e,this._onChangeCallback()}get order(){return this._order}set order(e){this._order=e,this._onChangeCallback()}set(e,t,n,r=this._order){return this._x=e,this._y=t,this._z=n,this._order=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._order)}copy(e){return this._x=e._x,this._y=e._y,this._z=e._z,this._order=e._order,this._onChangeCallback(),this}setFromRotationMatrix(e,t=this._order,n=!0){let r=e.elements,s=r[0],c=r[4],l=r[8],u=r[1],h=r[5],p=r[9],f=r[2],m=r[6],g=r[10];switch(t){case"XYZ":this._y=Math.asin(St(l,-1,1)),Math.abs(l)<.9999999?(this._x=Math.atan2(-p,g),this._z=Math.atan2(-c,s)):(this._x=Math.atan2(m,h),this._z=0);break;case"YXZ":this._x=Math.asin(-St(p,-1,1)),Math.abs(p)<.9999999?(this._y=Math.atan2(l,g),this._z=Math.atan2(u,h)):(this._y=Math.atan2(-f,s),this._z=0);break;case"ZXY":this._x=Math.asin(St(m,-1,1)),Math.abs(m)<.9999999?(this._y=Math.atan2(-f,g),this._z=Math.atan2(-c,h)):(this._y=0,this._z=Math.atan2(u,s));break;case"ZYX":this._y=Math.asin(-St(f,-1,1)),Math.abs(f)<.9999999?(this._x=Math.atan2(m,g),this._z=Math.atan2(u,s)):(this._x=0,this._z=Math.atan2(-c,h));break;case"YZX":this._z=Math.asin(St(u,-1,1)),Math.abs(u)<.9999999?(this._x=Math.atan2(-p,h),this._y=Math.atan2(-f,s)):(this._x=0,this._y=Math.atan2(l,g));break;case"XZY":this._z=Math.asin(-St(c,-1,1)),Math.abs(c)<.9999999?(this._x=Math.atan2(m,h),this._y=Math.atan2(l,s)):(this._x=Math.atan2(-p,g),this._y=0);break;default:console.warn("THREE.Euler: .setFromRotationMatrix() encountered an unknown order: "+t)}return this._order=t,n===!0&&this._onChangeCallback(),this}setFromQuaternion(e,t,n){return jd.makeRotationFromQuaternion(e),this.setFromRotationMatrix(jd,t,n)}setFromVector3(e,t=this._order){return this.set(e.x,e.y,e.z,t)}reorder(e){return Kd.setFromEuler(this),this.setFromQuaternion(Kd,e)}equals(e){return e._x===this._x&&e._y===this._y&&e._z===this._z&&e._order===this._order}fromArray(e){return this._x=e[0],this._y=e[1],this._z=e[2],e[3]!==void 0&&(this._order=e[3]),this._onChangeCallback(),this}toArray(e=[],t=0){return e[t]=this._x,e[t+1]=this._y,e[t+2]=this._z,e[t+3]=this._order,e}_onChange(e){return this._onChangeCallback=e,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._order}};Mn.DEFAULT_ORDER="XYZ";var No=class{constructor(){this.mask=1}set(e){this.mask=(1<<e|0)>>>0}enable(e){this.mask|=1<<e|0}enableAll(){this.mask=-1}toggle(e){this.mask^=1<<e|0}disable(e){this.mask&=~(1<<e|0)}disableAll(){this.mask=0}test(e){return(this.mask&e.mask)!==0}isEnabled(e){return(this.mask&(1<<e|0))!==0}},fx=0,Qd=new K,As=new Kn,Ki=new Dt,Qa=new K,Eo=new K,dx=new K,px=new Kn,ep=new K(1,0,0),tp=new K(0,1,0),np=new K(0,0,1),ip={type:"added"},mx={type:"removed"},Cs={type:"childadded",child:null},Wh={type:"childremoved",child:null},an=class i extends nr{constructor(){super(),this.isObject3D=!0,Object.defineProperty(this,"id",{value:fx++}),this.uuid=ca(),this.name="",this.type="Object3D",this.parent=null,this.children=[],this.up=i.DEFAULT_UP.clone();let e=new K,t=new Mn,n=new Kn,r=new K(1,1,1);function s(){n.setFromEuler(t,!1)}function c(){t.setFromQuaternion(n,void 0,!1)}t._onChange(s),n._onChange(c),Object.defineProperties(this,{position:{configurable:!0,enumerable:!0,value:e},rotation:{configurable:!0,enumerable:!0,value:t},quaternion:{configurable:!0,enumerable:!0,value:n},scale:{configurable:!0,enumerable:!0,value:r},modelViewMatrix:{value:new Dt},normalMatrix:{value:new ft}}),this.matrix=new Dt,this.matrixWorld=new Dt,this.matrixAutoUpdate=i.DEFAULT_MATRIX_AUTO_UPDATE,this.matrixWorldAutoUpdate=i.DEFAULT_MATRIX_WORLD_AUTO_UPDATE,this.matrixWorldNeedsUpdate=!1,this.layers=new No,this.visible=!0,this.castShadow=!1,this.receiveShadow=!1,this.frustumCulled=!0,this.renderOrder=0,this.animations=[],this.customDepthMaterial=void 0,this.customDistanceMaterial=void 0,this.userData={}}onBeforeShadow(){}onAfterShadow(){}onBeforeRender(){}onAfterRender(){}applyMatrix4(e){this.matrixAutoUpdate&&this.updateMatrix(),this.matrix.premultiply(e),this.matrix.decompose(this.position,this.quaternion,this.scale)}applyQuaternion(e){return this.quaternion.premultiply(e),this}setRotationFromAxisAngle(e,t){this.quaternion.setFromAxisAngle(e,t)}setRotationFromEuler(e){this.quaternion.setFromEuler(e,!0)}setRotationFromMatrix(e){this.quaternion.setFromRotationMatrix(e)}setRotationFromQuaternion(e){this.quaternion.copy(e)}rotateOnAxis(e,t){return As.setFromAxisAngle(e,t),this.quaternion.multiply(As),this}rotateOnWorldAxis(e,t){return As.setFromAxisAngle(e,t),this.quaternion.premultiply(As),this}rotateX(e){return this.rotateOnAxis(ep,e)}rotateY(e){return this.rotateOnAxis(tp,e)}rotateZ(e){return this.rotateOnAxis(np,e)}translateOnAxis(e,t){return Qd.copy(e).applyQuaternion(this.quaternion),this.position.add(Qd.multiplyScalar(t)),this}translateX(e){return this.translateOnAxis(ep,e)}translateY(e){return this.translateOnAxis(tp,e)}translateZ(e){return this.translateOnAxis(np,e)}localToWorld(e){return this.updateWorldMatrix(!0,!1),e.applyMatrix4(this.matrixWorld)}worldToLocal(e){return this.updateWorldMatrix(!0,!1),e.applyMatrix4(Ki.copy(this.matrixWorld).invert())}lookAt(e,t,n){e.isVector3?Qa.copy(e):Qa.set(e,t,n);let r=this.parent;this.updateWorldMatrix(!0,!1),Eo.setFromMatrixPosition(this.matrixWorld),this.isCamera||this.isLight?Ki.lookAt(Eo,Qa,this.up):Ki.lookAt(Qa,Eo,this.up),this.quaternion.setFromRotationMatrix(Ki),r&&(Ki.extractRotation(r.matrixWorld),As.setFromRotationMatrix(Ki),this.quaternion.premultiply(As.invert()))}add(e){if(arguments.length>1){for(let t=0;t<arguments.length;t++)this.add(arguments[t]);return this}return e===this?(console.error("THREE.Object3D.add: object can't be added as a child of itself.",e),this):(e&&e.isObject3D?(e.removeFromParent(),e.parent=this,this.children.push(e),e.dispatchEvent(ip),Cs.child=e,this.dispatchEvent(Cs),Cs.child=null):console.error("THREE.Object3D.add: object not an instance of THREE.Object3D.",e),this)}remove(e){if(arguments.length>1){for(let n=0;n<arguments.length;n++)this.remove(arguments[n]);return this}let t=this.children.indexOf(e);return t!==-1&&(e.parent=null,this.children.splice(t,1),e.dispatchEvent(mx),Wh.child=e,this.dispatchEvent(Wh),Wh.child=null),this}removeFromParent(){let e=this.parent;return e!==null&&e.remove(this),this}clear(){return this.remove(...this.children)}attach(e){return this.updateWorldMatrix(!0,!1),Ki.copy(this.matrixWorld).invert(),e.parent!==null&&(e.parent.updateWorldMatrix(!0,!1),Ki.multiply(e.parent.matrixWorld)),e.applyMatrix4(Ki),e.removeFromParent(),e.parent=this,this.children.push(e),e.updateWorldMatrix(!1,!0),e.dispatchEvent(ip),Cs.child=e,this.dispatchEvent(Cs),Cs.child=null,this}getObjectById(e){return this.getObjectByProperty("id",e)}getObjectByName(e){return this.getObjectByProperty("name",e)}getObjectByProperty(e,t){if(this[e]===t)return this;for(let n=0,r=this.children.length;n<r;n++){let c=this.children[n].getObjectByProperty(e,t);if(c!==void 0)return c}}getObjectsByProperty(e,t,n=[]){this[e]===t&&n.push(this);let r=this.children;for(let s=0,c=r.length;s<c;s++)r[s].getObjectsByProperty(e,t,n);return n}getWorldPosition(e){return this.updateWorldMatrix(!0,!1),e.setFromMatrixPosition(this.matrixWorld)}getWorldQuaternion(e){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(Eo,e,dx),e}getWorldScale(e){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(Eo,px,e),e}getWorldDirection(e){this.updateWorldMatrix(!0,!1);let t=this.matrixWorld.elements;return e.set(t[8],t[9],t[10]).normalize()}raycast(){}traverse(e){e(this);let t=this.children;for(let n=0,r=t.length;n<r;n++)t[n].traverse(e)}traverseVisible(e){if(this.visible===!1)return;e(this);let t=this.children;for(let n=0,r=t.length;n<r;n++)t[n].traverseVisible(e)}traverseAncestors(e){let t=this.parent;t!==null&&(e(t),t.traverseAncestors(e))}updateMatrix(){this.matrix.compose(this.position,this.quaternion,this.scale),this.matrixWorldNeedsUpdate=!0}updateMatrixWorld(e){this.matrixAutoUpdate&&this.updateMatrix(),(this.matrixWorldNeedsUpdate||e)&&(this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),this.matrixWorldNeedsUpdate=!1,e=!0);let t=this.children;for(let n=0,r=t.length;n<r;n++)t[n].updateMatrixWorld(e)}updateWorldMatrix(e,t){let n=this.parent;if(e===!0&&n!==null&&n.updateWorldMatrix(!0,!1),this.matrixAutoUpdate&&this.updateMatrix(),this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),t===!0){let r=this.children;for(let s=0,c=r.length;s<c;s++)r[s].updateWorldMatrix(!1,!0)}}toJSON(e){let t=e===void 0||typeof e=="string",n={};t&&(e={geometries:{},materials:{},textures:{},images:{},shapes:{},skeletons:{},animations:{},nodes:{}},n.metadata={version:4.7,type:"Object",generator:"Object3D.toJSON"});let r={};r.uuid=this.uuid,r.type=this.type,this.name!==""&&(r.name=this.name),this.castShadow===!0&&(r.castShadow=!0),this.receiveShadow===!0&&(r.receiveShadow=!0),this.visible===!1&&(r.visible=!1),this.frustumCulled===!1&&(r.frustumCulled=!1),this.renderOrder!==0&&(r.renderOrder=this.renderOrder),Object.keys(this.userData).length>0&&(r.userData=this.userData),r.layers=this.layers.mask,r.matrix=this.matrix.toArray(),r.up=this.up.toArray(),this.matrixAutoUpdate===!1&&(r.matrixAutoUpdate=!1),this.isInstancedMesh&&(r.type="InstancedMesh",r.count=this.count,r.instanceMatrix=this.instanceMatrix.toJSON(),this.instanceColor!==null&&(r.instanceColor=this.instanceColor.toJSON())),this.isBatchedMesh&&(r.type="BatchedMesh",r.perObjectFrustumCulled=this.perObjectFrustumCulled,r.sortObjects=this.sortObjects,r.drawRanges=this._drawRanges,r.reservedRanges=this._reservedRanges,r.geometryInfo=this._geometryInfo.map(l=>({...l,boundingBox:l.boundingBox?l.boundingBox.toJSON():void 0,boundingSphere:l.boundingSphere?l.boundingSphere.toJSON():void 0})),r.instanceInfo=this._instanceInfo.map(l=>({...l})),r.availableInstanceIds=this._availableInstanceIds.slice(),r.availableGeometryIds=this._availableGeometryIds.slice(),r.nextIndexStart=this._nextIndexStart,r.nextVertexStart=this._nextVertexStart,r.geometryCount=this._geometryCount,r.maxInstanceCount=this._maxInstanceCount,r.maxVertexCount=this._maxVertexCount,r.maxIndexCount=this._maxIndexCount,r.geometryInitialized=this._geometryInitialized,r.matricesTexture=this._matricesTexture.toJSON(e),r.indirectTexture=this._indirectTexture.toJSON(e),this._colorsTexture!==null&&(r.colorsTexture=this._colorsTexture.toJSON(e)),this.boundingSphere!==null&&(r.boundingSphere=this.boundingSphere.toJSON()),this.boundingBox!==null&&(r.boundingBox=this.boundingBox.toJSON()));function s(l,u){return l[u.uuid]===void 0&&(l[u.uuid]=u.toJSON(e)),u.uuid}if(this.isScene)this.background&&(this.background.isColor?r.background=this.background.toJSON():this.background.isTexture&&(r.background=this.background.toJSON(e).uuid)),this.environment&&this.environment.isTexture&&this.environment.isRenderTargetTexture!==!0&&(r.environment=this.environment.toJSON(e).uuid);else if(this.isMesh||this.isLine||this.isPoints){r.geometry=s(e.geometries,this.geometry);let l=this.geometry.parameters;if(l!==void 0&&l.shapes!==void 0){let u=l.shapes;if(Array.isArray(u))for(let h=0,p=u.length;h<p;h++){let f=u[h];s(e.shapes,f)}else s(e.shapes,u)}}if(this.isSkinnedMesh&&(r.bindMode=this.bindMode,r.bindMatrix=this.bindMatrix.toArray(),this.skeleton!==void 0&&(s(e.skeletons,this.skeleton),r.skeleton=this.skeleton.uuid)),this.material!==void 0)if(Array.isArray(this.material)){let l=[];for(let u=0,h=this.material.length;u<h;u++)l.push(s(e.materials,this.material[u]));r.material=l}else r.material=s(e.materials,this.material);if(this.children.length>0){r.children=[];for(let l=0;l<this.children.length;l++)r.children.push(this.children[l].toJSON(e).object)}if(this.animations.length>0){r.animations=[];for(let l=0;l<this.animations.length;l++){let u=this.animations[l];r.animations.push(s(e.animations,u))}}if(t){let l=c(e.geometries),u=c(e.materials),h=c(e.textures),p=c(e.images),f=c(e.shapes),m=c(e.skeletons),g=c(e.animations),x=c(e.nodes);l.length>0&&(n.geometries=l),u.length>0&&(n.materials=u),h.length>0&&(n.textures=h),p.length>0&&(n.images=p),f.length>0&&(n.shapes=f),m.length>0&&(n.skeletons=m),g.length>0&&(n.animations=g),x.length>0&&(n.nodes=x)}return n.object=r,n;function c(l){let u=[];for(let h in l){let p=l[h];delete p.metadata,u.push(p)}return u}}clone(e){return new this.constructor().copy(this,e)}copy(e,t=!0){if(this.name=e.name,this.up.copy(e.up),this.position.copy(e.position),this.rotation.order=e.rotation.order,this.quaternion.copy(e.quaternion),this.scale.copy(e.scale),this.matrix.copy(e.matrix),this.matrixWorld.copy(e.matrixWorld),this.matrixAutoUpdate=e.matrixAutoUpdate,this.matrixWorldAutoUpdate=e.matrixWorldAutoUpdate,this.matrixWorldNeedsUpdate=e.matrixWorldNeedsUpdate,this.layers.mask=e.layers.mask,this.visible=e.visible,this.castShadow=e.castShadow,this.receiveShadow=e.receiveShadow,this.frustumCulled=e.frustumCulled,this.renderOrder=e.renderOrder,this.animations=e.animations.slice(),this.userData=JSON.parse(JSON.stringify(e.userData)),t===!0)for(let n=0;n<e.children.length;n++){let r=e.children[n];this.add(r.clone())}return this}};an.DEFAULT_UP=new K(0,1,0);an.DEFAULT_MATRIX_AUTO_UPDATE=!0;an.DEFAULT_MATRIX_WORLD_AUTO_UPDATE=!0;var ai=new K,Qi=new K,Xh=new K,er=new K,Rs=new K,Ps=new K,rp=new K,qh=new K,$h=new K,Yh=new K,Zh=new Pt,Jh=new Pt,jh=new Pt,yr=class i{constructor(e=new K,t=new K,n=new K){this.a=e,this.b=t,this.c=n}static getNormal(e,t,n,r){r.subVectors(n,t),ai.subVectors(e,t),r.cross(ai);let s=r.lengthSq();return s>0?r.multiplyScalar(1/Math.sqrt(s)):r.set(0,0,0)}static getBarycoord(e,t,n,r,s){ai.subVectors(r,t),Qi.subVectors(n,t),Xh.subVectors(e,t);let c=ai.dot(ai),l=ai.dot(Qi),u=ai.dot(Xh),h=Qi.dot(Qi),p=Qi.dot(Xh),f=c*h-l*l;if(f===0)return s.set(0,0,0),null;let m=1/f,g=(h*u-l*p)*m,x=(c*p-l*u)*m;return s.set(1-g-x,x,g)}static containsPoint(e,t,n,r){return this.getBarycoord(e,t,n,r,er)===null?!1:er.x>=0&&er.y>=0&&er.x+er.y<=1}static getInterpolation(e,t,n,r,s,c,l,u){return this.getBarycoord(e,t,n,r,er)===null?(u.x=0,u.y=0,"z"in u&&(u.z=0),"w"in u&&(u.w=0),null):(u.setScalar(0),u.addScaledVector(s,er.x),u.addScaledVector(c,er.y),u.addScaledVector(l,er.z),u)}static getInterpolatedAttribute(e,t,n,r,s,c){return Zh.setScalar(0),Jh.setScalar(0),jh.setScalar(0),Zh.fromBufferAttribute(e,t),Jh.fromBufferAttribute(e,n),jh.fromBufferAttribute(e,r),c.setScalar(0),c.addScaledVector(Zh,s.x),c.addScaledVector(Jh,s.y),c.addScaledVector(jh,s.z),c}static isFrontFacing(e,t,n,r){return ai.subVectors(n,t),Qi.subVectors(e,t),ai.cross(Qi).dot(r)<0}set(e,t,n){return this.a.copy(e),this.b.copy(t),this.c.copy(n),this}setFromPointsAndIndices(e,t,n,r){return this.a.copy(e[t]),this.b.copy(e[n]),this.c.copy(e[r]),this}setFromAttributeAndIndices(e,t,n,r){return this.a.fromBufferAttribute(e,t),this.b.fromBufferAttribute(e,n),this.c.fromBufferAttribute(e,r),this}clone(){return new this.constructor().copy(this)}copy(e){return this.a.copy(e.a),this.b.copy(e.b),this.c.copy(e.c),this}getArea(){return ai.subVectors(this.c,this.b),Qi.subVectors(this.a,this.b),ai.cross(Qi).length()*.5}getMidpoint(e){return e.addVectors(this.a,this.b).add(this.c).multiplyScalar(1/3)}getNormal(e){return i.getNormal(this.a,this.b,this.c,e)}getPlane(e){return e.setFromCoplanarPoints(this.a,this.b,this.c)}getBarycoord(e,t){return i.getBarycoord(e,this.a,this.b,this.c,t)}getInterpolation(e,t,n,r,s){return i.getInterpolation(e,this.a,this.b,this.c,t,n,r,s)}containsPoint(e){return i.containsPoint(e,this.a,this.b,this.c)}isFrontFacing(e){return i.isFrontFacing(this.a,this.b,this.c,e)}intersectsBox(e){return e.intersectsTriangle(this)}closestPointToPoint(e,t){let n=this.a,r=this.b,s=this.c,c,l;Rs.subVectors(r,n),Ps.subVectors(s,n),qh.subVectors(e,n);let u=Rs.dot(qh),h=Ps.dot(qh);if(u<=0&&h<=0)return t.copy(n);$h.subVectors(e,r);let p=Rs.dot($h),f=Ps.dot($h);if(p>=0&&f<=p)return t.copy(r);let m=u*f-p*h;if(m<=0&&u>=0&&p<=0)return c=u/(u-p),t.copy(n).addScaledVector(Rs,c);Yh.subVectors(e,s);let g=Rs.dot(Yh),x=Ps.dot(Yh);if(x>=0&&g<=x)return t.copy(s);let b=g*h-u*x;if(b<=0&&h>=0&&x<=0)return l=h/(h-x),t.copy(n).addScaledVector(Ps,l);let y=p*x-g*f;if(y<=0&&f-p>=0&&g-x>=0)return rp.subVectors(s,r),l=(f-p)/(f-p+(g-x)),t.copy(r).addScaledVector(rp,l);let v=1/(y+b+m);return c=b*v,l=m*v,t.copy(n).addScaledVector(Rs,c).addScaledVector(Ps,l)}equals(e){return e.a.equals(this.a)&&e.b.equals(this.b)&&e.c.equals(this.c)}},om={aliceblue:15792383,antiquewhite:16444375,aqua:65535,aquamarine:8388564,azure:15794175,beige:16119260,bisque:16770244,black:0,blanchedalmond:16772045,blue:255,blueviolet:9055202,brown:10824234,burlywood:14596231,cadetblue:6266528,chartreuse:8388352,chocolate:13789470,coral:16744272,cornflowerblue:6591981,cornsilk:16775388,crimson:14423100,cyan:65535,darkblue:139,darkcyan:35723,darkgoldenrod:12092939,darkgray:11119017,darkgreen:25600,darkgrey:11119017,darkkhaki:12433259,darkmagenta:9109643,darkolivegreen:5597999,darkorange:16747520,darkorchid:10040012,darkred:9109504,darksalmon:15308410,darkseagreen:9419919,darkslateblue:4734347,darkslategray:3100495,darkslategrey:3100495,darkturquoise:52945,darkviolet:9699539,deeppink:16716947,deepskyblue:49151,dimgray:6908265,dimgrey:6908265,dodgerblue:2003199,firebrick:11674146,floralwhite:16775920,forestgreen:2263842,fuchsia:16711935,gainsboro:14474460,ghostwhite:16316671,gold:16766720,goldenrod:14329120,gray:8421504,green:32768,greenyellow:11403055,grey:8421504,honeydew:15794160,hotpink:16738740,indianred:13458524,indigo:4915330,ivory:16777200,khaki:15787660,lavender:15132410,lavenderblush:16773365,lawngreen:8190976,lemonchiffon:16775885,lightblue:11393254,lightcoral:15761536,lightcyan:14745599,lightgoldenrodyellow:16448210,lightgray:13882323,lightgreen:9498256,lightgrey:13882323,lightpink:16758465,lightsalmon:16752762,lightseagreen:2142890,lightskyblue:8900346,lightslategray:7833753,lightslategrey:7833753,lightsteelblue:11584734,lightyellow:16777184,lime:65280,limegreen:3329330,linen:16445670,magenta:16711935,maroon:8388608,mediumaquamarine:6737322,mediumblue:205,mediumorchid:12211667,mediumpurple:9662683,mediumseagreen:3978097,mediumslateblue:8087790,mediumspringgreen:64154,mediumturquoise:4772300,mediumvioletred:13047173,midnightblue:1644912,mintcream:16121850,mistyrose:16770273,moccasin:16770229,navajowhite:16768685,navy:128,oldlace:16643558,olive:8421376,olivedrab:7048739,orange:16753920,orangered:16729344,orchid:14315734,palegoldenrod:15657130,palegreen:10025880,paleturquoise:11529966,palevioletred:14381203,papayawhip:16773077,peachpuff:16767673,peru:13468991,pink:16761035,plum:14524637,powderblue:11591910,purple:8388736,rebeccapurple:6697881,red:16711680,rosybrown:12357519,royalblue:4286945,saddlebrown:9127187,salmon:16416882,sandybrown:16032864,seagreen:3050327,seashell:16774638,sienna:10506797,silver:12632256,skyblue:8900331,slateblue:6970061,slategray:7372944,slategrey:7372944,snow:16775930,springgreen:65407,steelblue:4620980,tan:13808780,teal:32896,thistle:14204888,tomato:16737095,turquoise:4251856,violet:15631086,wheat:16113331,white:16777215,whitesmoke:16119285,yellow:16776960,yellowgreen:10145074},_r={h:0,s:0,l:0},ec={h:0,s:0,l:0};function Kh(i,e,t){return t<0&&(t+=1),t>1&&(t-=1),t<1/6?i+(e-i)*6*t:t<1/2?e:t<2/3?i+(e-i)*6*(2/3-t):i}var Je=class{constructor(e,t,n){return this.isColor=!0,this.r=1,this.g=1,this.b=1,this.set(e,t,n)}set(e,t,n){if(t===void 0&&n===void 0){let r=e;r&&r.isColor?this.copy(r):typeof r=="number"?this.setHex(r):typeof r=="string"&&this.setStyle(r)}else this.setRGB(e,t,n);return this}setScalar(e){return this.r=e,this.g=e,this.b=e,this}setHex(e,t=xn){return e=Math.floor(e),this.r=(e>>16&255)/255,this.g=(e>>8&255)/255,this.b=(e&255)/255,wt.colorSpaceToWorking(this,t),this}setRGB(e,t,n,r=wt.workingColorSpace){return this.r=e,this.g=t,this.b=n,wt.colorSpaceToWorking(this,r),this}setHSL(e,t,n,r=wt.workingColorSpace){if(e=sx(e,1),t=St(t,0,1),n=St(n,0,1),t===0)this.r=this.g=this.b=n;else{let s=n<=.5?n*(1+t):n+t-n*t,c=2*n-s;this.r=Kh(c,s,e+1/3),this.g=Kh(c,s,e),this.b=Kh(c,s,e-1/3)}return wt.colorSpaceToWorking(this,r),this}setStyle(e,t=xn){function n(s){s!==void 0&&parseFloat(s)<1&&console.warn("THREE.Color: Alpha component of "+e+" will be ignored.")}let r;if(r=/^(\w+)\(([^\)]*)\)/.exec(e)){let s,c=r[1],l=r[2];switch(c){case"rgb":case"rgba":if(s=/^\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setRGB(Math.min(255,parseInt(s[1],10))/255,Math.min(255,parseInt(s[2],10))/255,Math.min(255,parseInt(s[3],10))/255,t);if(s=/^\s*(\d+)\%\s*,\s*(\d+)\%\s*,\s*(\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setRGB(Math.min(100,parseInt(s[1],10))/100,Math.min(100,parseInt(s[2],10))/100,Math.min(100,parseInt(s[3],10))/100,t);break;case"hsl":case"hsla":if(s=/^\s*(\d*\.?\d+)\s*,\s*(\d*\.?\d+)\%\s*,\s*(\d*\.?\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(s[4]),this.setHSL(parseFloat(s[1])/360,parseFloat(s[2])/100,parseFloat(s[3])/100,t);break;default:console.warn("THREE.Color: Unknown color model "+e)}}else if(r=/^\#([A-Fa-f\d]+)$/.exec(e)){let s=r[1],c=s.length;if(c===3)return this.setRGB(parseInt(s.charAt(0),16)/15,parseInt(s.charAt(1),16)/15,parseInt(s.charAt(2),16)/15,t);if(c===6)return this.setHex(parseInt(s,16),t);console.warn("THREE.Color: Invalid hex color "+e)}else if(e&&e.length>0)return this.setColorName(e,t);return this}setColorName(e,t=xn){let n=om[e.toLowerCase()];return n!==void 0?this.setHex(n,t):console.warn("THREE.Color: Unknown color "+e),this}clone(){return new this.constructor(this.r,this.g,this.b)}copy(e){return this.r=e.r,this.g=e.g,this.b=e.b,this}copySRGBToLinear(e){return this.r=tr(e.r),this.g=tr(e.g),this.b=tr(e.b),this}copyLinearToSRGB(e){return this.r=Us(e.r),this.g=Us(e.g),this.b=Us(e.b),this}convertSRGBToLinear(){return this.copySRGBToLinear(this),this}convertLinearToSRGB(){return this.copyLinearToSRGB(this),this}getHex(e=xn){return wt.workingToColorSpace(gn.copy(this),e),Math.round(St(gn.r*255,0,255))*65536+Math.round(St(gn.g*255,0,255))*256+Math.round(St(gn.b*255,0,255))}getHexString(e=xn){return("000000"+this.getHex(e).toString(16)).slice(-6)}getHSL(e,t=wt.workingColorSpace){wt.workingToColorSpace(gn.copy(this),t);let n=gn.r,r=gn.g,s=gn.b,c=Math.max(n,r,s),l=Math.min(n,r,s),u,h,p=(l+c)/2;if(l===c)u=0,h=0;else{let f=c-l;switch(h=p<=.5?f/(c+l):f/(2-c-l),c){case n:u=(r-s)/f+(r<s?6:0);break;case r:u=(s-n)/f+2;break;case s:u=(n-r)/f+4;break}u/=6}return e.h=u,e.s=h,e.l=p,e}getRGB(e,t=wt.workingColorSpace){return wt.workingToColorSpace(gn.copy(this),t),e.r=gn.r,e.g=gn.g,e.b=gn.b,e}getStyle(e=xn){wt.workingToColorSpace(gn.copy(this),e);let t=gn.r,n=gn.g,r=gn.b;return e!==xn?`color(${e} ${t.toFixed(3)} ${n.toFixed(3)} ${r.toFixed(3)})`:`rgb(${Math.round(t*255)},${Math.round(n*255)},${Math.round(r*255)})`}offsetHSL(e,t,n){return this.getHSL(_r),this.setHSL(_r.h+e,_r.s+t,_r.l+n)}add(e){return this.r+=e.r,this.g+=e.g,this.b+=e.b,this}addColors(e,t){return this.r=e.r+t.r,this.g=e.g+t.g,this.b=e.b+t.b,this}addScalar(e){return this.r+=e,this.g+=e,this.b+=e,this}sub(e){return this.r=Math.max(0,this.r-e.r),this.g=Math.max(0,this.g-e.g),this.b=Math.max(0,this.b-e.b),this}multiply(e){return this.r*=e.r,this.g*=e.g,this.b*=e.b,this}multiplyScalar(e){return this.r*=e,this.g*=e,this.b*=e,this}lerp(e,t){return this.r+=(e.r-this.r)*t,this.g+=(e.g-this.g)*t,this.b+=(e.b-this.b)*t,this}lerpColors(e,t,n){return this.r=e.r+(t.r-e.r)*n,this.g=e.g+(t.g-e.g)*n,this.b=e.b+(t.b-e.b)*n,this}lerpHSL(e,t){this.getHSL(_r),e.getHSL(ec);let n=Lh(_r.h,ec.h,t),r=Lh(_r.s,ec.s,t),s=Lh(_r.l,ec.l,t);return this.setHSL(n,r,s),this}setFromVector3(e){return this.r=e.x,this.g=e.y,this.b=e.z,this}applyMatrix3(e){let t=this.r,n=this.g,r=this.b,s=e.elements;return this.r=s[0]*t+s[3]*n+s[6]*r,this.g=s[1]*t+s[4]*n+s[7]*r,this.b=s[2]*t+s[5]*n+s[8]*r,this}equals(e){return e.r===this.r&&e.g===this.g&&e.b===this.b}fromArray(e,t=0){return this.r=e[t],this.g=e[t+1],this.b=e[t+2],this}toArray(e=[],t=0){return e[t]=this.r,e[t+1]=this.g,e[t+2]=this.b,e}fromBufferAttribute(e,t){return this.r=e.getX(t),this.g=e.getY(t),this.b=e.getZ(t),this}toJSON(){return this.getHex()}*[Symbol.iterator](){yield this.r,yield this.g,yield this.b}},gn=new Je;Je.NAMES=om;var gx=0,Ni=class extends nr{constructor(){super(),this.isMaterial=!0,Object.defineProperty(this,"id",{value:gx++}),this.uuid=ca(),this.name="",this.type="Material",this.blending=qr,this.side=hi,this.vertexColors=!1,this.opacity=1,this.transparent=!1,this.alphaHash=!1,this.blendSrc=mc,this.blendDst=gc,this.blendEquation=Sr,this.blendSrcAlpha=null,this.blendDstAlpha=null,this.blendEquationAlpha=null,this.blendColor=new Je(0,0,0),this.blendAlpha=0,this.depthFunc=$r,this.depthTest=!0,this.depthWrite=!0,this.stencilWriteMask=255,this.stencilFunc=au,this.stencilRef=0,this.stencilFuncMask=255,this.stencilFail=Xr,this.stencilZFail=Xr,this.stencilZPass=Xr,this.stencilWrite=!1,this.clippingPlanes=null,this.clipIntersection=!1,this.clipShadows=!1,this.shadowSide=null,this.colorWrite=!0,this.precision=null,this.polygonOffset=!1,this.polygonOffsetFactor=0,this.polygonOffsetUnits=0,this.dithering=!1,this.alphaToCoverage=!1,this.premultipliedAlpha=!1,this.forceSinglePass=!1,this.allowOverride=!0,this.visible=!0,this.toneMapped=!0,this.userData={},this.version=0,this._alphaTest=0}get alphaTest(){return this._alphaTest}set alphaTest(e){this._alphaTest>0!=e>0&&this.version++,this._alphaTest=e}onBeforeRender(){}onBeforeCompile(){}customProgramCacheKey(){return this.onBeforeCompile.toString()}setValues(e){if(e!==void 0)for(let t in e){let n=e[t];if(n===void 0){console.warn(`THREE.Material: parameter '${t}' has value of undefined.`);continue}let r=this[t];if(r===void 0){console.warn(`THREE.Material: '${t}' is not a property of THREE.${this.type}.`);continue}r&&r.isColor?r.set(n):r&&r.isVector3&&n&&n.isVector3?r.copy(n):this[t]=n}}toJSON(e){let t=e===void 0||typeof e=="string";t&&(e={textures:{},images:{}});let n={metadata:{version:4.7,type:"Material",generator:"Material.toJSON"}};n.uuid=this.uuid,n.type=this.type,this.name!==""&&(n.name=this.name),this.color&&this.color.isColor&&(n.color=this.color.getHex()),this.roughness!==void 0&&(n.roughness=this.roughness),this.metalness!==void 0&&(n.metalness=this.metalness),this.sheen!==void 0&&(n.sheen=this.sheen),this.sheenColor&&this.sheenColor.isColor&&(n.sheenColor=this.sheenColor.getHex()),this.sheenRoughness!==void 0&&(n.sheenRoughness=this.sheenRoughness),this.emissive&&this.emissive.isColor&&(n.emissive=this.emissive.getHex()),this.emissiveIntensity!==void 0&&this.emissiveIntensity!==1&&(n.emissiveIntensity=this.emissiveIntensity),this.specular&&this.specular.isColor&&(n.specular=this.specular.getHex()),this.specularIntensity!==void 0&&(n.specularIntensity=this.specularIntensity),this.specularColor&&this.specularColor.isColor&&(n.specularColor=this.specularColor.getHex()),this.shininess!==void 0&&(n.shininess=this.shininess),this.clearcoat!==void 0&&(n.clearcoat=this.clearcoat),this.clearcoatRoughness!==void 0&&(n.clearcoatRoughness=this.clearcoatRoughness),this.clearcoatMap&&this.clearcoatMap.isTexture&&(n.clearcoatMap=this.clearcoatMap.toJSON(e).uuid),this.clearcoatRoughnessMap&&this.clearcoatRoughnessMap.isTexture&&(n.clearcoatRoughnessMap=this.clearcoatRoughnessMap.toJSON(e).uuid),this.clearcoatNormalMap&&this.clearcoatNormalMap.isTexture&&(n.clearcoatNormalMap=this.clearcoatNormalMap.toJSON(e).uuid,n.clearcoatNormalScale=this.clearcoatNormalScale.toArray()),this.sheenColorMap&&this.sheenColorMap.isTexture&&(n.sheenColorMap=this.sheenColorMap.toJSON(e).uuid),this.sheenRoughnessMap&&this.sheenRoughnessMap.isTexture&&(n.sheenRoughnessMap=this.sheenRoughnessMap.toJSON(e).uuid),this.dispersion!==void 0&&(n.dispersion=this.dispersion),this.iridescence!==void 0&&(n.iridescence=this.iridescence),this.iridescenceIOR!==void 0&&(n.iridescenceIOR=this.iridescenceIOR),this.iridescenceThicknessRange!==void 0&&(n.iridescenceThicknessRange=this.iridescenceThicknessRange),this.iridescenceMap&&this.iridescenceMap.isTexture&&(n.iridescenceMap=this.iridescenceMap.toJSON(e).uuid),this.iridescenceThicknessMap&&this.iridescenceThicknessMap.isTexture&&(n.iridescenceThicknessMap=this.iridescenceThicknessMap.toJSON(e).uuid),this.anisotropy!==void 0&&(n.anisotropy=this.anisotropy),this.anisotropyRotation!==void 0&&(n.anisotropyRotation=this.anisotropyRotation),this.anisotropyMap&&this.anisotropyMap.isTexture&&(n.anisotropyMap=this.anisotropyMap.toJSON(e).uuid),this.map&&this.map.isTexture&&(n.map=this.map.toJSON(e).uuid),this.matcap&&this.matcap.isTexture&&(n.matcap=this.matcap.toJSON(e).uuid),this.alphaMap&&this.alphaMap.isTexture&&(n.alphaMap=this.alphaMap.toJSON(e).uuid),this.lightMap&&this.lightMap.isTexture&&(n.lightMap=this.lightMap.toJSON(e).uuid,n.lightMapIntensity=this.lightMapIntensity),this.aoMap&&this.aoMap.isTexture&&(n.aoMap=this.aoMap.toJSON(e).uuid,n.aoMapIntensity=this.aoMapIntensity),this.bumpMap&&this.bumpMap.isTexture&&(n.bumpMap=this.bumpMap.toJSON(e).uuid,n.bumpScale=this.bumpScale),this.normalMap&&this.normalMap.isTexture&&(n.normalMap=this.normalMap.toJSON(e).uuid,n.normalMapType=this.normalMapType,n.normalScale=this.normalScale.toArray()),this.displacementMap&&this.displacementMap.isTexture&&(n.displacementMap=this.displacementMap.toJSON(e).uuid,n.displacementScale=this.displacementScale,n.displacementBias=this.displacementBias),this.roughnessMap&&this.roughnessMap.isTexture&&(n.roughnessMap=this.roughnessMap.toJSON(e).uuid),this.metalnessMap&&this.metalnessMap.isTexture&&(n.metalnessMap=this.metalnessMap.toJSON(e).uuid),this.emissiveMap&&this.emissiveMap.isTexture&&(n.emissiveMap=this.emissiveMap.toJSON(e).uuid),this.specularMap&&this.specularMap.isTexture&&(n.specularMap=this.specularMap.toJSON(e).uuid),this.specularIntensityMap&&this.specularIntensityMap.isTexture&&(n.specularIntensityMap=this.specularIntensityMap.toJSON(e).uuid),this.specularColorMap&&this.specularColorMap.isTexture&&(n.specularColorMap=this.specularColorMap.toJSON(e).uuid),this.envMap&&this.envMap.isTexture&&(n.envMap=this.envMap.toJSON(e).uuid,this.combine!==void 0&&(n.combine=this.combine)),this.envMapRotation!==void 0&&(n.envMapRotation=this.envMapRotation.toArray()),this.envMapIntensity!==void 0&&(n.envMapIntensity=this.envMapIntensity),this.reflectivity!==void 0&&(n.reflectivity=this.reflectivity),this.refractionRatio!==void 0&&(n.refractionRatio=this.refractionRatio),this.gradientMap&&this.gradientMap.isTexture&&(n.gradientMap=this.gradientMap.toJSON(e).uuid),this.transmission!==void 0&&(n.transmission=this.transmission),this.transmissionMap&&this.transmissionMap.isTexture&&(n.transmissionMap=this.transmissionMap.toJSON(e).uuid),this.thickness!==void 0&&(n.thickness=this.thickness),this.thicknessMap&&this.thicknessMap.isTexture&&(n.thicknessMap=this.thicknessMap.toJSON(e).uuid),this.attenuationDistance!==void 0&&this.attenuationDistance!==1/0&&(n.attenuationDistance=this.attenuationDistance),this.attenuationColor!==void 0&&(n.attenuationColor=this.attenuationColor.getHex()),this.size!==void 0&&(n.size=this.size),this.shadowSide!==null&&(n.shadowSide=this.shadowSide),this.sizeAttenuation!==void 0&&(n.sizeAttenuation=this.sizeAttenuation),this.blending!==qr&&(n.blending=this.blending),this.side!==hi&&(n.side=this.side),this.vertexColors===!0&&(n.vertexColors=!0),this.opacity<1&&(n.opacity=this.opacity),this.transparent===!0&&(n.transparent=!0),this.blendSrc!==mc&&(n.blendSrc=this.blendSrc),this.blendDst!==gc&&(n.blendDst=this.blendDst),this.blendEquation!==Sr&&(n.blendEquation=this.blendEquation),this.blendSrcAlpha!==null&&(n.blendSrcAlpha=this.blendSrcAlpha),this.blendDstAlpha!==null&&(n.blendDstAlpha=this.blendDstAlpha),this.blendEquationAlpha!==null&&(n.blendEquationAlpha=this.blendEquationAlpha),this.blendColor&&this.blendColor.isColor&&(n.blendColor=this.blendColor.getHex()),this.blendAlpha!==0&&(n.blendAlpha=this.blendAlpha),this.depthFunc!==$r&&(n.depthFunc=this.depthFunc),this.depthTest===!1&&(n.depthTest=this.depthTest),this.depthWrite===!1&&(n.depthWrite=this.depthWrite),this.colorWrite===!1&&(n.colorWrite=this.colorWrite),this.stencilWriteMask!==255&&(n.stencilWriteMask=this.stencilWriteMask),this.stencilFunc!==au&&(n.stencilFunc=this.stencilFunc),this.stencilRef!==0&&(n.stencilRef=this.stencilRef),this.stencilFuncMask!==255&&(n.stencilFuncMask=this.stencilFuncMask),this.stencilFail!==Xr&&(n.stencilFail=this.stencilFail),this.stencilZFail!==Xr&&(n.stencilZFail=this.stencilZFail),this.stencilZPass!==Xr&&(n.stencilZPass=this.stencilZPass),this.stencilWrite===!0&&(n.stencilWrite=this.stencilWrite),this.rotation!==void 0&&this.rotation!==0&&(n.rotation=this.rotation),this.polygonOffset===!0&&(n.polygonOffset=!0),this.polygonOffsetFactor!==0&&(n.polygonOffsetFactor=this.polygonOffsetFactor),this.polygonOffsetUnits!==0&&(n.polygonOffsetUnits=this.polygonOffsetUnits),this.linewidth!==void 0&&this.linewidth!==1&&(n.linewidth=this.linewidth),this.dashSize!==void 0&&(n.dashSize=this.dashSize),this.gapSize!==void 0&&(n.gapSize=this.gapSize),this.scale!==void 0&&(n.scale=this.scale),this.dithering===!0&&(n.dithering=!0),this.alphaTest>0&&(n.alphaTest=this.alphaTest),this.alphaHash===!0&&(n.alphaHash=!0),this.alphaToCoverage===!0&&(n.alphaToCoverage=!0),this.premultipliedAlpha===!0&&(n.premultipliedAlpha=!0),this.forceSinglePass===!0&&(n.forceSinglePass=!0),this.wireframe===!0&&(n.wireframe=!0),this.wireframeLinewidth>1&&(n.wireframeLinewidth=this.wireframeLinewidth),this.wireframeLinecap!=="round"&&(n.wireframeLinecap=this.wireframeLinecap),this.wireframeLinejoin!=="round"&&(n.wireframeLinejoin=this.wireframeLinejoin),this.flatShading===!0&&(n.flatShading=!0),this.visible===!1&&(n.visible=!1),this.toneMapped===!1&&(n.toneMapped=!1),this.fog===!1&&(n.fog=!1),Object.keys(this.userData).length>0&&(n.userData=this.userData);function r(s){let c=[];for(let l in s){let u=s[l];delete u.metadata,c.push(u)}return c}if(t){let s=r(e.textures),c=r(e.images);s.length>0&&(n.textures=s),c.length>0&&(n.images=c)}return n}clone(){return new this.constructor().copy(this)}copy(e){this.name=e.name,this.blending=e.blending,this.side=e.side,this.vertexColors=e.vertexColors,this.opacity=e.opacity,this.transparent=e.transparent,this.blendSrc=e.blendSrc,this.blendDst=e.blendDst,this.blendEquation=e.blendEquation,this.blendSrcAlpha=e.blendSrcAlpha,this.blendDstAlpha=e.blendDstAlpha,this.blendEquationAlpha=e.blendEquationAlpha,this.blendColor.copy(e.blendColor),this.blendAlpha=e.blendAlpha,this.depthFunc=e.depthFunc,this.depthTest=e.depthTest,this.depthWrite=e.depthWrite,this.stencilWriteMask=e.stencilWriteMask,this.stencilFunc=e.stencilFunc,this.stencilRef=e.stencilRef,this.stencilFuncMask=e.stencilFuncMask,this.stencilFail=e.stencilFail,this.stencilZFail=e.stencilZFail,this.stencilZPass=e.stencilZPass,this.stencilWrite=e.stencilWrite;let t=e.clippingPlanes,n=null;if(t!==null){let r=t.length;n=new Array(r);for(let s=0;s!==r;++s)n[s]=t[s].clone()}return this.clippingPlanes=n,this.clipIntersection=e.clipIntersection,this.clipShadows=e.clipShadows,this.shadowSide=e.shadowSide,this.colorWrite=e.colorWrite,this.precision=e.precision,this.polygonOffset=e.polygonOffset,this.polygonOffsetFactor=e.polygonOffsetFactor,this.polygonOffsetUnits=e.polygonOffsetUnits,this.dithering=e.dithering,this.alphaTest=e.alphaTest,this.alphaHash=e.alphaHash,this.alphaToCoverage=e.alphaToCoverage,this.premultipliedAlpha=e.premultipliedAlpha,this.forceSinglePass=e.forceSinglePass,this.visible=e.visible,this.toneMapped=e.toneMapped,this.userData=JSON.parse(JSON.stringify(e.userData)),this}dispose(){this.dispatchEvent({type:"dispose"})}set needsUpdate(e){e===!0&&this.version++}},ui=class extends Ni{constructor(e){super(),this.isMeshBasicMaterial=!0,this.type="MeshBasicMaterial",this.color=new Je(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Mn,this.combine=qc,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.specularMap=e.specularMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.combine=e.combine,this.reflectivity=e.reflectivity,this.refractionRatio=e.refractionRatio,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.fog=e.fog,this}};var Gt=new K,tc=new dt,_x=0,An=class{constructor(e,t,n=!1){if(Array.isArray(e))throw new TypeError("THREE.BufferAttribute: array should be a Typed Array.");this.isBufferAttribute=!0,Object.defineProperty(this,"id",{value:_x++}),this.name="",this.array=e,this.itemSize=t,this.count=e!==void 0?e.length/t:0,this.normalized=n,this.usage=cu,this.updateRanges=[],this.gpuType=mi,this.version=0}onUploadCallback(){}set needsUpdate(e){e===!0&&this.version++}setUsage(e){return this.usage=e,this}addUpdateRange(e,t){this.updateRanges.push({start:e,count:t})}clearUpdateRanges(){this.updateRanges.length=0}copy(e){return this.name=e.name,this.array=new e.array.constructor(e.array),this.itemSize=e.itemSize,this.count=e.count,this.normalized=e.normalized,this.usage=e.usage,this.gpuType=e.gpuType,this}copyAt(e,t,n){e*=this.itemSize,n*=t.itemSize;for(let r=0,s=this.itemSize;r<s;r++)this.array[e+r]=t.array[n+r];return this}copyArray(e){return this.array.set(e),this}applyMatrix3(e){if(this.itemSize===2)for(let t=0,n=this.count;t<n;t++)tc.fromBufferAttribute(this,t),tc.applyMatrix3(e),this.setXY(t,tc.x,tc.y);else if(this.itemSize===3)for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.applyMatrix3(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}applyMatrix4(e){for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.applyMatrix4(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}applyNormalMatrix(e){for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.applyNormalMatrix(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}transformDirection(e){for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.transformDirection(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}set(e,t=0){return this.array.set(e,t),this}getComponent(e,t){let n=this.array[e*this.itemSize+t];return this.normalized&&(n=bo(n,this.array)),n}setComponent(e,t,n){return this.normalized&&(n=Tn(n,this.array)),this.array[e*this.itemSize+t]=n,this}getX(e){let t=this.array[e*this.itemSize];return this.normalized&&(t=bo(t,this.array)),t}setX(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize]=t,this}getY(e){let t=this.array[e*this.itemSize+1];return this.normalized&&(t=bo(t,this.array)),t}setY(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize+1]=t,this}getZ(e){let t=this.array[e*this.itemSize+2];return this.normalized&&(t=bo(t,this.array)),t}setZ(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize+2]=t,this}getW(e){let t=this.array[e*this.itemSize+3];return this.normalized&&(t=bo(t,this.array)),t}setW(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize+3]=t,this}setXY(e,t,n){return e*=this.itemSize,this.normalized&&(t=Tn(t,this.array),n=Tn(n,this.array)),this.array[e+0]=t,this.array[e+1]=n,this}setXYZ(e,t,n,r){return e*=this.itemSize,this.normalized&&(t=Tn(t,this.array),n=Tn(n,this.array),r=Tn(r,this.array)),this.array[e+0]=t,this.array[e+1]=n,this.array[e+2]=r,this}setXYZW(e,t,n,r,s){return e*=this.itemSize,this.normalized&&(t=Tn(t,this.array),n=Tn(n,this.array),r=Tn(r,this.array),s=Tn(s,this.array)),this.array[e+0]=t,this.array[e+1]=n,this.array[e+2]=r,this.array[e+3]=s,this}onUpload(e){return this.onUploadCallback=e,this}clone(){return new this.constructor(this.array,this.itemSize).copy(this)}toJSON(){let e={itemSize:this.itemSize,type:this.array.constructor.name,array:Array.from(this.array),normalized:this.normalized};return this.name!==""&&(e.name=this.name),this.usage!==cu&&(e.usage=this.usage),e}};var Oo=class extends An{constructor(e,t,n){super(new Uint16Array(e),t,n)}};var ko=class extends An{constructor(e,t,n){super(new Uint32Array(e),t,n)}};var lt=class extends An{constructor(e,t,n){super(new Float32Array(e),t,n)}},vx=0,jn=new Dt,Qh=new an,Is=new K,kn=new Ui,To=new Ui,jt=new K,zt=class i extends nr{constructor(){super(),this.isBufferGeometry=!0,Object.defineProperty(this,"id",{value:vx++}),this.uuid=ca(),this.name="",this.type="BufferGeometry",this.index=null,this.indirect=null,this.attributes={},this.morphAttributes={},this.morphTargetsRelative=!1,this.groups=[],this.boundingBox=null,this.boundingSphere=null,this.drawRange={start:0,count:1/0},this.userData={}}getIndex(){return this.index}setIndex(e){return Array.isArray(e)?this.index=new(Uu(e)?ko:Oo)(e,1):this.index=e,this}setIndirect(e){return this.indirect=e,this}getIndirect(){return this.indirect}getAttribute(e){return this.attributes[e]}setAttribute(e,t){return this.attributes[e]=t,this}deleteAttribute(e){return delete this.attributes[e],this}hasAttribute(e){return this.attributes[e]!==void 0}addGroup(e,t,n=0){this.groups.push({start:e,count:t,materialIndex:n})}clearGroups(){this.groups=[]}setDrawRange(e,t){this.drawRange.start=e,this.drawRange.count=t}applyMatrix4(e){let t=this.attributes.position;t!==void 0&&(t.applyMatrix4(e),t.needsUpdate=!0);let n=this.attributes.normal;if(n!==void 0){let s=new ft().getNormalMatrix(e);n.applyNormalMatrix(s),n.needsUpdate=!0}let r=this.attributes.tangent;return r!==void 0&&(r.transformDirection(e),r.needsUpdate=!0),this.boundingBox!==null&&this.computeBoundingBox(),this.boundingSphere!==null&&this.computeBoundingSphere(),this}applyQuaternion(e){return jn.makeRotationFromQuaternion(e),this.applyMatrix4(jn),this}rotateX(e){return jn.makeRotationX(e),this.applyMatrix4(jn),this}rotateY(e){return jn.makeRotationY(e),this.applyMatrix4(jn),this}rotateZ(e){return jn.makeRotationZ(e),this.applyMatrix4(jn),this}translate(e,t,n){return jn.makeTranslation(e,t,n),this.applyMatrix4(jn),this}scale(e,t,n){return jn.makeScale(e,t,n),this.applyMatrix4(jn),this}lookAt(e){return Qh.lookAt(e),Qh.updateMatrix(),this.applyMatrix4(Qh.matrix),this}center(){return this.computeBoundingBox(),this.boundingBox.getCenter(Is).negate(),this.translate(Is.x,Is.y,Is.z),this}setFromPoints(e){let t=this.getAttribute("position");if(t===void 0){let n=[];for(let r=0,s=e.length;r<s;r++){let c=e[r];n.push(c.x,c.y,c.z||0)}this.setAttribute("position",new lt(n,3))}else{let n=Math.min(e.length,t.count);for(let r=0;r<n;r++){let s=e[r];t.setXYZ(r,s.x,s.y,s.z||0)}e.length>t.count&&console.warn("THREE.BufferGeometry: Buffer size too small for points data. Use .dispose() and create a new geometry."),t.needsUpdate=!0}return this}computeBoundingBox(){this.boundingBox===null&&(this.boundingBox=new Ui);let e=this.attributes.position,t=this.morphAttributes.position;if(e&&e.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingBox(): GLBufferAttribute requires a manual bounding box.",this),this.boundingBox.set(new K(-1/0,-1/0,-1/0),new K(1/0,1/0,1/0));return}if(e!==void 0){if(this.boundingBox.setFromBufferAttribute(e),t)for(let n=0,r=t.length;n<r;n++){let s=t[n];kn.setFromBufferAttribute(s),this.morphTargetsRelative?(jt.addVectors(this.boundingBox.min,kn.min),this.boundingBox.expandByPoint(jt),jt.addVectors(this.boundingBox.max,kn.max),this.boundingBox.expandByPoint(jt)):(this.boundingBox.expandByPoint(kn.min),this.boundingBox.expandByPoint(kn.max))}}else this.boundingBox.makeEmpty();(isNaN(this.boundingBox.min.x)||isNaN(this.boundingBox.min.y)||isNaN(this.boundingBox.min.z))&&console.error('THREE.BufferGeometry.computeBoundingBox(): Computed min/max have NaN values. The "position" attribute is likely to have NaN values.',this)}computeBoundingSphere(){this.boundingSphere===null&&(this.boundingSphere=new ir);let e=this.attributes.position,t=this.morphAttributes.position;if(e&&e.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingSphere(): GLBufferAttribute requires a manual bounding sphere.",this),this.boundingSphere.set(new K,1/0);return}if(e){let n=this.boundingSphere.center;if(kn.setFromBufferAttribute(e),t)for(let s=0,c=t.length;s<c;s++){let l=t[s];To.setFromBufferAttribute(l),this.morphTargetsRelative?(jt.addVectors(kn.min,To.min),kn.expandByPoint(jt),jt.addVectors(kn.max,To.max),kn.expandByPoint(jt)):(kn.expandByPoint(To.min),kn.expandByPoint(To.max))}kn.getCenter(n);let r=0;for(let s=0,c=e.count;s<c;s++)jt.fromBufferAttribute(e,s),r=Math.max(r,n.distanceToSquared(jt));if(t)for(let s=0,c=t.length;s<c;s++){let l=t[s],u=this.morphTargetsRelative;for(let h=0,p=l.count;h<p;h++)jt.fromBufferAttribute(l,h),u&&(Is.fromBufferAttribute(e,h),jt.add(Is)),r=Math.max(r,n.distanceToSquared(jt))}this.boundingSphere.radius=Math.sqrt(r),isNaN(this.boundingSphere.radius)&&console.error('THREE.BufferGeometry.computeBoundingSphere(): Computed radius is NaN. The "position" attribute is likely to have NaN values.',this)}}computeTangents(){let e=this.index,t=this.attributes;if(e===null||t.position===void 0||t.normal===void 0||t.uv===void 0){console.error("THREE.BufferGeometry: .computeTangents() failed. Missing required attributes (index, position, normal or uv)");return}let n=t.position,r=t.normal,s=t.uv;this.hasAttribute("tangent")===!1&&this.setAttribute("tangent",new An(new Float32Array(4*n.count),4));let c=this.getAttribute("tangent"),l=[],u=[];for(let F=0;F<n.count;F++)l[F]=new K,u[F]=new K;let h=new K,p=new K,f=new K,m=new dt,g=new dt,x=new dt,b=new K,y=new K;function v(F,P,A){h.fromBufferAttribute(n,F),p.fromBufferAttribute(n,P),f.fromBufferAttribute(n,A),m.fromBufferAttribute(s,F),g.fromBufferAttribute(s,P),x.fromBufferAttribute(s,A),p.sub(h),f.sub(h),g.sub(m),x.sub(m);let B=1/(g.x*x.y-x.x*g.y);isFinite(B)&&(b.copy(p).multiplyScalar(x.y).addScaledVector(f,-g.y).multiplyScalar(B),y.copy(f).multiplyScalar(g.x).addScaledVector(p,-x.x).multiplyScalar(B),l[F].add(b),l[P].add(b),l[A].add(b),u[F].add(y),u[P].add(y),u[A].add(y))}let T=this.groups;T.length===0&&(T=[{start:0,count:e.count}]);for(let F=0,P=T.length;F<P;++F){let A=T[F],B=A.start,U=A.count;for(let H=B,W=B+U;H<W;H+=3)v(e.getX(H+0),e.getX(H+1),e.getX(H+2))}let w=new K,M=new K,R=new K,C=new K;function O(F){R.fromBufferAttribute(r,F),C.copy(R);let P=l[F];w.copy(P),w.sub(R.multiplyScalar(R.dot(P))).normalize(),M.crossVectors(C,P);let B=M.dot(u[F])<0?-1:1;c.setXYZW(F,w.x,w.y,w.z,B)}for(let F=0,P=T.length;F<P;++F){let A=T[F],B=A.start,U=A.count;for(let H=B,W=B+U;H<W;H+=3)O(e.getX(H+0)),O(e.getX(H+1)),O(e.getX(H+2))}}computeVertexNormals(){let e=this.index,t=this.getAttribute("position");if(t!==void 0){let n=this.getAttribute("normal");if(n===void 0)n=new An(new Float32Array(t.count*3),3),this.setAttribute("normal",n);else for(let m=0,g=n.count;m<g;m++)n.setXYZ(m,0,0,0);let r=new K,s=new K,c=new K,l=new K,u=new K,h=new K,p=new K,f=new K;if(e)for(let m=0,g=e.count;m<g;m+=3){let x=e.getX(m+0),b=e.getX(m+1),y=e.getX(m+2);r.fromBufferAttribute(t,x),s.fromBufferAttribute(t,b),c.fromBufferAttribute(t,y),p.subVectors(c,s),f.subVectors(r,s),p.cross(f),l.fromBufferAttribute(n,x),u.fromBufferAttribute(n,b),h.fromBufferAttribute(n,y),l.add(p),u.add(p),h.add(p),n.setXYZ(x,l.x,l.y,l.z),n.setXYZ(b,u.x,u.y,u.z),n.setXYZ(y,h.x,h.y,h.z)}else for(let m=0,g=t.count;m<g;m+=3)r.fromBufferAttribute(t,m+0),s.fromBufferAttribute(t,m+1),c.fromBufferAttribute(t,m+2),p.subVectors(c,s),f.subVectors(r,s),p.cross(f),n.setXYZ(m+0,p.x,p.y,p.z),n.setXYZ(m+1,p.x,p.y,p.z),n.setXYZ(m+2,p.x,p.y,p.z);this.normalizeNormals(),n.needsUpdate=!0}}normalizeNormals(){let e=this.attributes.normal;for(let t=0,n=e.count;t<n;t++)jt.fromBufferAttribute(e,t),jt.normalize(),e.setXYZ(t,jt.x,jt.y,jt.z)}toNonIndexed(){function e(l,u){let h=l.array,p=l.itemSize,f=l.normalized,m=new h.constructor(u.length*p),g=0,x=0;for(let b=0,y=u.length;b<y;b++){l.isInterleavedBufferAttribute?g=u[b]*l.data.stride+l.offset:g=u[b]*p;for(let v=0;v<p;v++)m[x++]=h[g++]}return new An(m,p,f)}if(this.index===null)return console.warn("THREE.BufferGeometry.toNonIndexed(): BufferGeometry is already non-indexed."),this;let t=new i,n=this.index.array,r=this.attributes;for(let l in r){let u=r[l],h=e(u,n);t.setAttribute(l,h)}let s=this.morphAttributes;for(let l in s){let u=[],h=s[l];for(let p=0,f=h.length;p<f;p++){let m=h[p],g=e(m,n);u.push(g)}t.morphAttributes[l]=u}t.morphTargetsRelative=this.morphTargetsRelative;let c=this.groups;for(let l=0,u=c.length;l<u;l++){let h=c[l];t.addGroup(h.start,h.count,h.materialIndex)}return t}toJSON(){let e={metadata:{version:4.7,type:"BufferGeometry",generator:"BufferGeometry.toJSON"}};if(e.uuid=this.uuid,e.type=this.type,this.name!==""&&(e.name=this.name),Object.keys(this.userData).length>0&&(e.userData=this.userData),this.parameters!==void 0){let u=this.parameters;for(let h in u)u[h]!==void 0&&(e[h]=u[h]);return e}e.data={attributes:{}};let t=this.index;t!==null&&(e.data.index={type:t.array.constructor.name,array:Array.prototype.slice.call(t.array)});let n=this.attributes;for(let u in n){let h=n[u];e.data.attributes[u]=h.toJSON(e.data)}let r={},s=!1;for(let u in this.morphAttributes){let h=this.morphAttributes[u],p=[];for(let f=0,m=h.length;f<m;f++){let g=h[f];p.push(g.toJSON(e.data))}p.length>0&&(r[u]=p,s=!0)}s&&(e.data.morphAttributes=r,e.data.morphTargetsRelative=this.morphTargetsRelative);let c=this.groups;c.length>0&&(e.data.groups=JSON.parse(JSON.stringify(c)));let l=this.boundingSphere;return l!==null&&(e.data.boundingSphere=l.toJSON()),e}clone(){return new this.constructor().copy(this)}copy(e){this.index=null,this.attributes={},this.morphAttributes={},this.groups=[],this.boundingBox=null,this.boundingSphere=null;let t={};this.name=e.name;let n=e.index;n!==null&&this.setIndex(n.clone());let r=e.attributes;for(let h in r){let p=r[h];this.setAttribute(h,p.clone(t))}let s=e.morphAttributes;for(let h in s){let p=[],f=s[h];for(let m=0,g=f.length;m<g;m++)p.push(f[m].clone(t));this.morphAttributes[h]=p}this.morphTargetsRelative=e.morphTargetsRelative;let c=e.groups;for(let h=0,p=c.length;h<p;h++){let f=c[h];this.addGroup(f.start,f.count,f.materialIndex)}let l=e.boundingBox;l!==null&&(this.boundingBox=l.clone());let u=e.boundingSphere;return u!==null&&(this.boundingSphere=u.clone()),this.drawRange.start=e.drawRange.start,this.drawRange.count=e.drawRange.count,this.userData=e.userData,this}dispose(){this.dispatchEvent({type:"dispose"})}},sp=new Dt,Gr=new Uo,nc=new ir,op=new K,ic=new K,rc=new K,sc=new K,eu=new K,oc=new K,ap=new K,ac=new K,kt=class extends an{constructor(e=new zt,t=new ui){super(),this.isMesh=!0,this.type="Mesh",this.geometry=e,this.material=t,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.count=1,this.updateMorphTargets()}copy(e,t){return super.copy(e,t),e.morphTargetInfluences!==void 0&&(this.morphTargetInfluences=e.morphTargetInfluences.slice()),e.morphTargetDictionary!==void 0&&(this.morphTargetDictionary=Object.assign({},e.morphTargetDictionary)),this.material=Array.isArray(e.material)?e.material.slice():e.material,this.geometry=e.geometry,this}updateMorphTargets(){let t=this.geometry.morphAttributes,n=Object.keys(t);if(n.length>0){let r=t[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let s=0,c=r.length;s<c;s++){let l=r[s].name||String(s);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=s}}}}getVertexPosition(e,t){let n=this.geometry,r=n.attributes.position,s=n.morphAttributes.position,c=n.morphTargetsRelative;t.fromBufferAttribute(r,e);let l=this.morphTargetInfluences;if(s&&l){oc.set(0,0,0);for(let u=0,h=s.length;u<h;u++){let p=l[u],f=s[u];p!==0&&(eu.fromBufferAttribute(f,e),c?oc.addScaledVector(eu,p):oc.addScaledVector(eu.sub(t),p))}t.add(oc)}return t}raycast(e,t){let n=this.geometry,r=this.material,s=this.matrixWorld;r!==void 0&&(n.boundingSphere===null&&n.computeBoundingSphere(),nc.copy(n.boundingSphere),nc.applyMatrix4(s),Gr.copy(e.ray).recast(e.near),!(nc.containsPoint(Gr.origin)===!1&&(Gr.intersectSphere(nc,op)===null||Gr.origin.distanceToSquared(op)>(e.far-e.near)**2))&&(sp.copy(s).invert(),Gr.copy(e.ray).applyMatrix4(sp),!(n.boundingBox!==null&&Gr.intersectsBox(n.boundingBox)===!1)&&this._computeIntersections(e,t,Gr)))}_computeIntersections(e,t,n){let r,s=this.geometry,c=this.material,l=s.index,u=s.attributes.position,h=s.attributes.uv,p=s.attributes.uv1,f=s.attributes.normal,m=s.groups,g=s.drawRange;if(l!==null)if(Array.isArray(c))for(let x=0,b=m.length;x<b;x++){let y=m[x],v=c[y.materialIndex],T=Math.max(y.start,g.start),w=Math.min(l.count,Math.min(y.start+y.count,g.start+g.count));for(let M=T,R=w;M<R;M+=3){let C=l.getX(M),O=l.getX(M+1),F=l.getX(M+2);r=cc(this,v,e,n,h,p,f,C,O,F),r&&(r.faceIndex=Math.floor(M/3),r.face.materialIndex=y.materialIndex,t.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(l.count,g.start+g.count);for(let y=x,v=b;y<v;y+=3){let T=l.getX(y),w=l.getX(y+1),M=l.getX(y+2);r=cc(this,c,e,n,h,p,f,T,w,M),r&&(r.faceIndex=Math.floor(y/3),t.push(r))}}else if(u!==void 0)if(Array.isArray(c))for(let x=0,b=m.length;x<b;x++){let y=m[x],v=c[y.materialIndex],T=Math.max(y.start,g.start),w=Math.min(u.count,Math.min(y.start+y.count,g.start+g.count));for(let M=T,R=w;M<R;M+=3){let C=M,O=M+1,F=M+2;r=cc(this,v,e,n,h,p,f,C,O,F),r&&(r.faceIndex=Math.floor(M/3),r.face.materialIndex=y.materialIndex,t.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(u.count,g.start+g.count);for(let y=x,v=b;y<v;y+=3){let T=y,w=y+1,M=y+2;r=cc(this,c,e,n,h,p,f,T,w,M),r&&(r.faceIndex=Math.floor(y/3),t.push(r))}}}};function yx(i,e,t,n,r,s,c,l){let u;if(e.side===cn?u=n.intersectTriangle(c,s,r,!0,l):u=n.intersectTriangle(r,s,c,e.side===hi,l),u===null)return null;ac.copy(l),ac.applyMatrix4(i.matrixWorld);let h=t.ray.origin.distanceTo(ac);return h<t.near||h>t.far?null:{distance:h,point:ac.clone(),object:i}}function cc(i,e,t,n,r,s,c,l,u,h){i.getVertexPosition(l,ic),i.getVertexPosition(u,rc),i.getVertexPosition(h,sc);let p=yx(i,e,t,n,ic,rc,sc,ap);if(p){let f=new K;yr.getBarycoord(ap,ic,rc,sc,f),r&&(p.uv=yr.getInterpolatedAttribute(r,l,u,h,f,new dt)),s&&(p.uv1=yr.getInterpolatedAttribute(s,l,u,h,f,new dt)),c&&(p.normal=yr.getInterpolatedAttribute(c,l,u,h,f,new K),p.normal.dot(n.direction)>0&&p.normal.multiplyScalar(-1));let m={a:l,b:u,c:h,normal:new K,materialIndex:0};yr.getNormal(ic,rc,sc,m.normal),p.face=m,p.barycoord=f}return p}var br=class i extends zt{constructor(e=1,t=1,n=1,r=1,s=1,c=1){super(),this.type="BoxGeometry",this.parameters={width:e,height:t,depth:n,widthSegments:r,heightSegments:s,depthSegments:c};let l=this;r=Math.floor(r),s=Math.floor(s),c=Math.floor(c);let u=[],h=[],p=[],f=[],m=0,g=0;x("z","y","x",-1,-1,n,t,e,c,s,0),x("z","y","x",1,-1,n,t,-e,c,s,1),x("x","z","y",1,1,e,n,t,r,c,2),x("x","z","y",1,-1,e,n,-t,r,c,3),x("x","y","z",1,-1,e,t,n,r,s,4),x("x","y","z",-1,-1,e,t,-n,r,s,5),this.setIndex(u),this.setAttribute("position",new lt(h,3)),this.setAttribute("normal",new lt(p,3)),this.setAttribute("uv",new lt(f,2));function x(b,y,v,T,w,M,R,C,O,F,P){let A=M/O,B=R/F,U=M/2,H=R/2,W=C/2,Y=O+1,q=F+1,$=0,G=0,j=new K;for(let ie=0;ie<q;ie++){let ge=ie*B-H;for(let De=0;De<Y;De++){let $e=De*A-U;j[b]=$e*T,j[y]=ge*w,j[v]=W,h.push(j.x,j.y,j.z),j[b]=0,j[y]=0,j[v]=C>0?1:-1,p.push(j.x,j.y,j.z),f.push(De/O),f.push(1-ie/F),$+=1}}for(let ie=0;ie<F;ie++)for(let ge=0;ge<O;ge++){let De=m+ge+Y*ie,$e=m+ge+Y*(ie+1),at=m+(ge+1)+Y*(ie+1),rt=m+(ge+1)+Y*ie;u.push(De,$e,rt),u.push($e,at,rt),G+=6}l.addGroup(g,G,P),g+=G,m+=$}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.width,e.height,e.depth,e.widthSegments,e.heightSegments,e.depthSegments)}};function Qr(i){let e={};for(let t in i){e[t]={};for(let n in i[t]){let r=i[t][n];r&&(r.isColor||r.isMatrix3||r.isMatrix4||r.isVector2||r.isVector3||r.isVector4||r.isTexture||r.isQuaternion)?r.isRenderTargetTexture?(console.warn("UniformsUtils: Textures of render targets cannot be cloned via cloneUniforms() or mergeUniforms()."),e[t][n]=null):e[t][n]=r.clone():Array.isArray(r)?e[t][n]=r.slice():e[t][n]=r}}return e}function _n(i){let e={};for(let t=0;t<i.length;t++){let n=Qr(i[t]);for(let r in n)e[r]=n[r]}return e}function xx(i){let e=[];for(let t=0;t<i.length;t++)e.push(i[t].clone());return e}function Nu(i){let e=i.getRenderTarget();return e===null?i.outputColorSpace:e.isXRRenderTarget===!0?e.texture.colorSpace:wt.workingColorSpace}var am={clone:Qr,merge:_n},Sx=`void main() {
	gl_Position = projectionMatrix * modelViewMatrix * vec4( position, 1.0 );
}`,bx=`void main() {
	gl_FragColor = vec4( 1.0, 0.0, 0.0, 1.0 );
}`,fi=class extends Ni{constructor(e){super(),this.isShaderMaterial=!0,this.type="ShaderMaterial",this.defines={},this.uniforms={},this.uniformsGroups=[],this.vertexShader=Sx,this.fragmentShader=bx,this.linewidth=1,this.wireframe=!1,this.wireframeLinewidth=1,this.fog=!1,this.lights=!1,this.clipping=!1,this.forceSinglePass=!0,this.extensions={clipCullDistance:!1,multiDraw:!1},this.defaultAttributeValues={color:[1,1,1],uv:[0,0],uv1:[0,0]},this.index0AttributeName=void 0,this.uniformsNeedUpdate=!1,this.glslVersion=null,e!==void 0&&this.setValues(e)}copy(e){return super.copy(e),this.fragmentShader=e.fragmentShader,this.vertexShader=e.vertexShader,this.uniforms=Qr(e.uniforms),this.uniformsGroups=xx(e.uniformsGroups),this.defines=Object.assign({},e.defines),this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.fog=e.fog,this.lights=e.lights,this.clipping=e.clipping,this.extensions=Object.assign({},e.extensions),this.glslVersion=e.glslVersion,this}toJSON(e){let t=super.toJSON(e);t.glslVersion=this.glslVersion,t.uniforms={};for(let r in this.uniforms){let c=this.uniforms[r].value;c&&c.isTexture?t.uniforms[r]={type:"t",value:c.toJSON(e).uuid}:c&&c.isColor?t.uniforms[r]={type:"c",value:c.getHex()}:c&&c.isVector2?t.uniforms[r]={type:"v2",value:c.toArray()}:c&&c.isVector3?t.uniforms[r]={type:"v3",value:c.toArray()}:c&&c.isVector4?t.uniforms[r]={type:"v4",value:c.toArray()}:c&&c.isMatrix3?t.uniforms[r]={type:"m3",value:c.toArray()}:c&&c.isMatrix4?t.uniforms[r]={type:"m4",value:c.toArray()}:t.uniforms[r]={value:c}}Object.keys(this.defines).length>0&&(t.defines=this.defines),t.vertexShader=this.vertexShader,t.fragmentShader=this.fragmentShader,t.lights=this.lights,t.clipping=this.clipping;let n={};for(let r in this.extensions)this.extensions[r]===!0&&(n[r]=!0);return Object.keys(n).length>0&&(t.extensions=n),t}},Bo=class extends an{constructor(){super(),this.isCamera=!0,this.type="Camera",this.matrixWorldInverse=new Dt,this.projectionMatrix=new Dt,this.projectionMatrixInverse=new Dt,this.coordinateSystem=ci,this._reversedDepth=!1}get reversedDepth(){return this._reversedDepth}copy(e,t){return super.copy(e,t),this.matrixWorldInverse.copy(e.matrixWorldInverse),this.projectionMatrix.copy(e.projectionMatrix),this.projectionMatrixInverse.copy(e.projectionMatrixInverse),this.coordinateSystem=e.coordinateSystem,this}getWorldDirection(e){return super.getWorldDirection(e).negate()}updateMatrixWorld(e){super.updateMatrixWorld(e),this.matrixWorldInverse.copy(this.matrixWorld).invert()}updateWorldMatrix(e,t){super.updateWorldMatrix(e,t),this.matrixWorldInverse.copy(this.matrixWorld).invert()}clone(){return new this.constructor().copy(this)}},vr=new K,cp=new dt,lp=new dt,Sn=class extends Bo{constructor(e=50,t=1,n=.1,r=2e3){super(),this.isPerspectiveCamera=!0,this.type="PerspectiveCamera",this.fov=e,this.zoom=1,this.near=n,this.far=r,this.focus=10,this.aspect=t,this.view=null,this.filmGauge=35,this.filmOffset=0,this.updateProjectionMatrix()}copy(e,t){return super.copy(e,t),this.fov=e.fov,this.zoom=e.zoom,this.near=e.near,this.far=e.far,this.focus=e.focus,this.aspect=e.aspect,this.view=e.view===null?null:Object.assign({},e.view),this.filmGauge=e.filmGauge,this.filmOffset=e.filmOffset,this}setFocalLength(e){let t=.5*this.getFilmHeight()/e;this.fov=yc*2*Math.atan(t),this.updateProjectionMatrix()}getFocalLength(){let e=Math.tan(Fh*.5*this.fov);return .5*this.getFilmHeight()/e}getEffectiveFOV(){return yc*2*Math.atan(Math.tan(Fh*.5*this.fov)/this.zoom)}getFilmWidth(){return this.filmGauge*Math.min(this.aspect,1)}getFilmHeight(){return this.filmGauge/Math.max(this.aspect,1)}getViewBounds(e,t,n){vr.set(-1,-1,.5).applyMatrix4(this.projectionMatrixInverse),t.set(vr.x,vr.y).multiplyScalar(-e/vr.z),vr.set(1,1,.5).applyMatrix4(this.projectionMatrixInverse),n.set(vr.x,vr.y).multiplyScalar(-e/vr.z)}getViewSize(e,t){return this.getViewBounds(e,cp,lp),t.subVectors(lp,cp)}setViewOffset(e,t,n,r,s,c){this.aspect=e/t,this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=e,this.view.fullHeight=t,this.view.offsetX=n,this.view.offsetY=r,this.view.width=s,this.view.height=c,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let e=this.near,t=e*Math.tan(Fh*.5*this.fov)/this.zoom,n=2*t,r=this.aspect*n,s=-.5*r,c=this.view;if(this.view!==null&&this.view.enabled){let u=c.fullWidth,h=c.fullHeight;s+=c.offsetX*r/u,t-=c.offsetY*n/h,r*=c.width/u,n*=c.height/h}let l=this.filmOffset;l!==0&&(s+=e*l/this.getFilmWidth()),this.projectionMatrix.makePerspective(s,s+r,t,t-n,e,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(e){let t=super.toJSON(e);return t.object.fov=this.fov,t.object.zoom=this.zoom,t.object.near=this.near,t.object.far=this.far,t.object.focus=this.focus,t.object.aspect=this.aspect,this.view!==null&&(t.object.view=Object.assign({},this.view)),t.object.filmGauge=this.filmGauge,t.object.filmOffset=this.filmOffset,t}},Ds=-90,Fs=1,Mc=class extends an{constructor(e,t,n){super(),this.type="CubeCamera",this.renderTarget=n,this.coordinateSystem=null,this.activeMipmapLevel=0;let r=new Sn(Ds,Fs,e,t);r.layers=this.layers,this.add(r);let s=new Sn(Ds,Fs,e,t);s.layers=this.layers,this.add(s);let c=new Sn(Ds,Fs,e,t);c.layers=this.layers,this.add(c);let l=new Sn(Ds,Fs,e,t);l.layers=this.layers,this.add(l);let u=new Sn(Ds,Fs,e,t);u.layers=this.layers,this.add(u);let h=new Sn(Ds,Fs,e,t);h.layers=this.layers,this.add(h)}updateCoordinateSystem(){let e=this.coordinateSystem,t=this.children.concat(),[n,r,s,c,l,u]=t;for(let h of t)this.remove(h);if(e===ci)n.up.set(0,1,0),n.lookAt(1,0,0),r.up.set(0,1,0),r.lookAt(-1,0,0),s.up.set(0,0,-1),s.lookAt(0,1,0),c.up.set(0,0,1),c.lookAt(0,-1,0),l.up.set(0,1,0),l.lookAt(0,0,1),u.up.set(0,1,0),u.lookAt(0,0,-1);else if(e===Do)n.up.set(0,-1,0),n.lookAt(-1,0,0),r.up.set(0,-1,0),r.lookAt(1,0,0),s.up.set(0,0,1),s.lookAt(0,1,0),c.up.set(0,0,-1),c.lookAt(0,-1,0),l.up.set(0,-1,0),l.lookAt(0,0,1),u.up.set(0,-1,0),u.lookAt(0,0,-1);else throw new Error("THREE.CubeCamera.updateCoordinateSystem(): Invalid coordinate system: "+e);for(let h of t)this.add(h),h.updateMatrixWorld()}update(e,t){this.parent===null&&this.updateMatrixWorld();let{renderTarget:n,activeMipmapLevel:r}=this;this.coordinateSystem!==e.coordinateSystem&&(this.coordinateSystem=e.coordinateSystem,this.updateCoordinateSystem());let[s,c,l,u,h,p]=this.children,f=e.getRenderTarget(),m=e.getActiveCubeFace(),g=e.getActiveMipmapLevel(),x=e.xr.enabled;e.xr.enabled=!1;let b=n.texture.generateMipmaps;n.texture.generateMipmaps=!1,e.setRenderTarget(n,0,r),e.render(t,s),e.setRenderTarget(n,1,r),e.render(t,c),e.setRenderTarget(n,2,r),e.render(t,l),e.setRenderTarget(n,3,r),e.render(t,u),e.setRenderTarget(n,4,r),e.render(t,h),n.texture.generateMipmaps=b,e.setRenderTarget(n,5,r),e.render(t,p),e.setRenderTarget(f,m,g),e.xr.enabled=x,n.texture.needsPMREMUpdate=!0}},zo=class extends bn{constructor(e=[],t=jr,n,r,s,c,l,u,h,p){super(e,t,n,r,s,c,l,u,h,p),this.isCubeTexture=!0,this.flipY=!1}get images(){return this.image}set images(e){this.image=e}},wc=class extends Li{constructor(e=1,t={}){super(e,e,t),this.isWebGLCubeRenderTarget=!0;let n={width:e,height:e,depth:1},r=[n,n,n,n,n,n];this.texture=new zo(r),this._setTextureOptions(t),this.texture.isRenderTargetTexture=!0}fromEquirectangularTexture(e,t){this.texture.type=t.type,this.texture.colorSpace=t.colorSpace,this.texture.generateMipmaps=t.generateMipmaps,this.texture.minFilter=t.minFilter,this.texture.magFilter=t.magFilter;let n={uniforms:{tEquirect:{value:null}},vertexShader:`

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
			`},r=new br(5,5,5),s=new fi({name:"CubemapFromEquirect",uniforms:Qr(n.uniforms),vertexShader:n.vertexShader,fragmentShader:n.fragmentShader,side:cn,blending:rr});s.uniforms.tEquirect.value=t;let c=new kt(r,s),l=t.minFilter;return t.minFilter===ki&&(t.minFilter=Bn),new Mc(1,10,this).update(e,c),t.minFilter=l,c.geometry.dispose(),c.material.dispose(),this}clear(e,t=!0,n=!0,r=!0){let s=e.getRenderTarget();for(let c=0;c<6;c++)e.setRenderTarget(this,c),e.clear(t,n,r);e.setRenderTarget(s)}},li=class extends an{constructor(){super(),this.isGroup=!0,this.type="Group"}},Mx={type:"move"},zs=class{constructor(){this._targetRay=null,this._grip=null,this._hand=null}getHandSpace(){return this._hand===null&&(this._hand=new li,this._hand.matrixAutoUpdate=!1,this._hand.visible=!1,this._hand.joints={},this._hand.inputState={pinching:!1}),this._hand}getTargetRaySpace(){return this._targetRay===null&&(this._targetRay=new li,this._targetRay.matrixAutoUpdate=!1,this._targetRay.visible=!1,this._targetRay.hasLinearVelocity=!1,this._targetRay.linearVelocity=new K,this._targetRay.hasAngularVelocity=!1,this._targetRay.angularVelocity=new K),this._targetRay}getGripSpace(){return this._grip===null&&(this._grip=new li,this._grip.matrixAutoUpdate=!1,this._grip.visible=!1,this._grip.hasLinearVelocity=!1,this._grip.linearVelocity=new K,this._grip.hasAngularVelocity=!1,this._grip.angularVelocity=new K),this._grip}dispatchEvent(e){return this._targetRay!==null&&this._targetRay.dispatchEvent(e),this._grip!==null&&this._grip.dispatchEvent(e),this._hand!==null&&this._hand.dispatchEvent(e),this}connect(e){if(e&&e.hand){let t=this._hand;if(t)for(let n of e.hand.values())this._getHandJoint(t,n)}return this.dispatchEvent({type:"connected",data:e}),this}disconnect(e){return this.dispatchEvent({type:"disconnected",data:e}),this._targetRay!==null&&(this._targetRay.visible=!1),this._grip!==null&&(this._grip.visible=!1),this._hand!==null&&(this._hand.visible=!1),this}update(e,t,n){let r=null,s=null,c=null,l=this._targetRay,u=this._grip,h=this._hand;if(e&&t.session.visibilityState!=="visible-blurred"){if(h&&e.hand){c=!0;for(let b of e.hand.values()){let y=t.getJointPose(b,n),v=this._getHandJoint(h,b);y!==null&&(v.matrix.fromArray(y.transform.matrix),v.matrix.decompose(v.position,v.rotation,v.scale),v.matrixWorldNeedsUpdate=!0,v.jointRadius=y.radius),v.visible=y!==null}let p=h.joints["index-finger-tip"],f=h.joints["thumb-tip"],m=p.position.distanceTo(f.position),g=.02,x=.005;h.inputState.pinching&&m>g+x?(h.inputState.pinching=!1,this.dispatchEvent({type:"pinchend",handedness:e.handedness,target:this})):!h.inputState.pinching&&m<=g-x&&(h.inputState.pinching=!0,this.dispatchEvent({type:"pinchstart",handedness:e.handedness,target:this}))}else u!==null&&e.gripSpace&&(s=t.getPose(e.gripSpace,n),s!==null&&(u.matrix.fromArray(s.transform.matrix),u.matrix.decompose(u.position,u.rotation,u.scale),u.matrixWorldNeedsUpdate=!0,s.linearVelocity?(u.hasLinearVelocity=!0,u.linearVelocity.copy(s.linearVelocity)):u.hasLinearVelocity=!1,s.angularVelocity?(u.hasAngularVelocity=!0,u.angularVelocity.copy(s.angularVelocity)):u.hasAngularVelocity=!1));l!==null&&(r=t.getPose(e.targetRaySpace,n),r===null&&s!==null&&(r=s),r!==null&&(l.matrix.fromArray(r.transform.matrix),l.matrix.decompose(l.position,l.rotation,l.scale),l.matrixWorldNeedsUpdate=!0,r.linearVelocity?(l.hasLinearVelocity=!0,l.linearVelocity.copy(r.linearVelocity)):l.hasLinearVelocity=!1,r.angularVelocity?(l.hasAngularVelocity=!0,l.angularVelocity.copy(r.angularVelocity)):l.hasAngularVelocity=!1,this.dispatchEvent(Mx)))}return l!==null&&(l.visible=r!==null),u!==null&&(u.visible=s!==null),h!==null&&(h.visible=c!==null),this}_getHandJoint(e,t){if(e.joints[t.jointName]===void 0){let n=new li;n.matrixAutoUpdate=!1,n.visible=!1,e.joints[t.jointName]=n,e.add(n)}return e.joints[t.jointName]}},Vo=class i{constructor(e,t=25e-5){this.isFogExp2=!0,this.name="",this.color=new Je(e),this.density=t}clone(){return new i(this.color,this.density)}toJSON(){return{type:"FogExp2",name:this.name,color:this.color.getHex(),density:this.density}}};var lu=class extends an{constructor(){super(),this.isScene=!0,this.type="Scene",this.background=null,this.environment=null,this.fog=null,this.backgroundBlurriness=0,this.backgroundIntensity=1,this.backgroundRotation=new Mn,this.environmentIntensity=1,this.environmentRotation=new Mn,this.overrideMaterial=null,typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}copy(e,t){return super.copy(e,t),e.background!==null&&(this.background=e.background.clone()),e.environment!==null&&(this.environment=e.environment.clone()),e.fog!==null&&(this.fog=e.fog.clone()),this.backgroundBlurriness=e.backgroundBlurriness,this.backgroundIntensity=e.backgroundIntensity,this.backgroundRotation.copy(e.backgroundRotation),this.environmentIntensity=e.environmentIntensity,this.environmentRotation.copy(e.environmentRotation),e.overrideMaterial!==null&&(this.overrideMaterial=e.overrideMaterial.clone()),this.matrixAutoUpdate=e.matrixAutoUpdate,this}toJSON(e){let t=super.toJSON(e);return this.fog!==null&&(t.object.fog=this.fog.toJSON()),this.backgroundBlurriness>0&&(t.object.backgroundBlurriness=this.backgroundBlurriness),this.backgroundIntensity!==1&&(t.object.backgroundIntensity=this.backgroundIntensity),t.object.backgroundRotation=this.backgroundRotation.toArray(),this.environmentIntensity!==1&&(t.object.environmentIntensity=this.environmentIntensity),t.object.environmentRotation=this.environmentRotation.toArray(),t}};var Vs=class extends bn{constructor(e=null,t=1,n=1,r,s,c,l,u,h=Cn,p=Cn,f,m){super(null,c,l,u,h,p,r,s,f,m),this.isDataTexture=!0,this.image={data:e,width:t,height:n},this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var Ho=class extends An{constructor(e,t,n,r=1){super(e,t,n),this.isInstancedBufferAttribute=!0,this.meshPerAttribute=r}copy(e){return super.copy(e),this.meshPerAttribute=e.meshPerAttribute,this}toJSON(){let e=super.toJSON();return e.meshPerAttribute=this.meshPerAttribute,e.isInstancedBufferAttribute=!0,e}},Ls=new Dt,hp=new Dt,lc=[],up=new Ui,wx=new Dt,Ao=new kt,Co=new ir,Go=class extends kt{constructor(e,t,n){super(e,t),this.isInstancedMesh=!0,this.instanceMatrix=new Ho(new Float32Array(n*16),16),this.instanceColor=null,this.morphTexture=null,this.count=n,this.boundingBox=null,this.boundingSphere=null;for(let r=0;r<n;r++)this.setMatrixAt(r,wx)}computeBoundingBox(){let e=this.geometry,t=this.count;this.boundingBox===null&&(this.boundingBox=new Ui),e.boundingBox===null&&e.computeBoundingBox(),this.boundingBox.makeEmpty();for(let n=0;n<t;n++)this.getMatrixAt(n,Ls),up.copy(e.boundingBox).applyMatrix4(Ls),this.boundingBox.union(up)}computeBoundingSphere(){let e=this.geometry,t=this.count;this.boundingSphere===null&&(this.boundingSphere=new ir),e.boundingSphere===null&&e.computeBoundingSphere(),this.boundingSphere.makeEmpty();for(let n=0;n<t;n++)this.getMatrixAt(n,Ls),Co.copy(e.boundingSphere).applyMatrix4(Ls),this.boundingSphere.union(Co)}copy(e,t){return super.copy(e,t),this.instanceMatrix.copy(e.instanceMatrix),e.morphTexture!==null&&(this.morphTexture=e.morphTexture.clone()),e.instanceColor!==null&&(this.instanceColor=e.instanceColor.clone()),this.count=e.count,e.boundingBox!==null&&(this.boundingBox=e.boundingBox.clone()),e.boundingSphere!==null&&(this.boundingSphere=e.boundingSphere.clone()),this}getColorAt(e,t){t.fromArray(this.instanceColor.array,e*3)}getMatrixAt(e,t){t.fromArray(this.instanceMatrix.array,e*16)}getMorphAt(e,t){let n=t.morphTargetInfluences,r=this.morphTexture.source.data.data,s=n.length+1,c=e*s+1;for(let l=0;l<n.length;l++)n[l]=r[c+l]}raycast(e,t){let n=this.matrixWorld,r=this.count;if(Ao.geometry=this.geometry,Ao.material=this.material,Ao.material!==void 0&&(this.boundingSphere===null&&this.computeBoundingSphere(),Co.copy(this.boundingSphere),Co.applyMatrix4(n),e.ray.intersectsSphere(Co)!==!1))for(let s=0;s<r;s++){this.getMatrixAt(s,Ls),hp.multiplyMatrices(n,Ls),Ao.matrixWorld=hp,Ao.raycast(e,lc);for(let c=0,l=lc.length;c<l;c++){let u=lc[c];u.instanceId=s,u.object=this,t.push(u)}lc.length=0}}setColorAt(e,t){this.instanceColor===null&&(this.instanceColor=new Ho(new Float32Array(this.instanceMatrix.count*3).fill(1),3)),t.toArray(this.instanceColor.array,e*3)}setMatrixAt(e,t){t.toArray(this.instanceMatrix.array,e*16)}setMorphAt(e,t){let n=t.morphTargetInfluences,r=n.length+1;this.morphTexture===null&&(this.morphTexture=new Vs(new Float32Array(r*this.count),r,this.count,Qc,mi));let s=this.morphTexture.source.data.data,c=0;for(let h=0;h<n.length;h++)c+=n[h];let l=this.geometry.morphTargetsRelative?1:1-c,u=r*e;s[u]=l,s.set(n,u+1)}updateMorphTargets(){}dispose(){this.dispatchEvent({type:"dispose"}),this.morphTexture!==null&&(this.morphTexture.dispose(),this.morphTexture=null)}},tu=new K,Ex=new K,Tx=new ft,Fi=class{constructor(e=new K(1,0,0),t=0){this.isPlane=!0,this.normal=e,this.constant=t}set(e,t){return this.normal.copy(e),this.constant=t,this}setComponents(e,t,n,r){return this.normal.set(e,t,n),this.constant=r,this}setFromNormalAndCoplanarPoint(e,t){return this.normal.copy(e),this.constant=-t.dot(this.normal),this}setFromCoplanarPoints(e,t,n){let r=tu.subVectors(n,t).cross(Ex.subVectors(e,t)).normalize();return this.setFromNormalAndCoplanarPoint(r,e),this}copy(e){return this.normal.copy(e.normal),this.constant=e.constant,this}normalize(){let e=1/this.normal.length();return this.normal.multiplyScalar(e),this.constant*=e,this}negate(){return this.constant*=-1,this.normal.negate(),this}distanceToPoint(e){return this.normal.dot(e)+this.constant}distanceToSphere(e){return this.distanceToPoint(e.center)-e.radius}projectPoint(e,t){return t.copy(e).addScaledVector(this.normal,-this.distanceToPoint(e))}intersectLine(e,t){let n=e.delta(tu),r=this.normal.dot(n);if(r===0)return this.distanceToPoint(e.start)===0?t.copy(e.start):null;let s=-(e.start.dot(this.normal)+this.constant)/r;return s<0||s>1?null:t.copy(e.start).addScaledVector(n,s)}intersectsLine(e){let t=this.distanceToPoint(e.start),n=this.distanceToPoint(e.end);return t<0&&n>0||n<0&&t>0}intersectsBox(e){return e.intersectsPlane(this)}intersectsSphere(e){return e.intersectsPlane(this)}coplanarPoint(e){return e.copy(this.normal).multiplyScalar(-this.constant)}applyMatrix4(e,t){let n=t||Tx.getNormalMatrix(e),r=this.coplanarPoint(tu).applyMatrix4(e),s=this.normal.applyMatrix3(n).normalize();return this.constant=-r.dot(s),this}translate(e){return this.constant-=e.dot(this.normal),this}equals(e){return e.normal.equals(this.normal)&&e.constant===this.constant}clone(){return new this.constructor().copy(this)}},Wr=new ir,Ax=new dt(.5,.5),hc=new K,Hs=class{constructor(e=new Fi,t=new Fi,n=new Fi,r=new Fi,s=new Fi,c=new Fi){this.planes=[e,t,n,r,s,c]}set(e,t,n,r,s,c){let l=this.planes;return l[0].copy(e),l[1].copy(t),l[2].copy(n),l[3].copy(r),l[4].copy(s),l[5].copy(c),this}copy(e){let t=this.planes;for(let n=0;n<6;n++)t[n].copy(e.planes[n]);return this}setFromProjectionMatrix(e,t=ci,n=!1){let r=this.planes,s=e.elements,c=s[0],l=s[1],u=s[2],h=s[3],p=s[4],f=s[5],m=s[6],g=s[7],x=s[8],b=s[9],y=s[10],v=s[11],T=s[12],w=s[13],M=s[14],R=s[15];if(r[0].setComponents(h-c,g-p,v-x,R-T).normalize(),r[1].setComponents(h+c,g+p,v+x,R+T).normalize(),r[2].setComponents(h+l,g+f,v+b,R+w).normalize(),r[3].setComponents(h-l,g-f,v-b,R-w).normalize(),n)r[4].setComponents(u,m,y,M).normalize(),r[5].setComponents(h-u,g-m,v-y,R-M).normalize();else if(r[4].setComponents(h-u,g-m,v-y,R-M).normalize(),t===ci)r[5].setComponents(h+u,g+m,v+y,R+M).normalize();else if(t===Do)r[5].setComponents(u,m,y,M).normalize();else throw new Error("THREE.Frustum.setFromProjectionMatrix(): Invalid coordinate system: "+t);return this}intersectsObject(e){if(e.boundingSphere!==void 0)e.boundingSphere===null&&e.computeBoundingSphere(),Wr.copy(e.boundingSphere).applyMatrix4(e.matrixWorld);else{let t=e.geometry;t.boundingSphere===null&&t.computeBoundingSphere(),Wr.copy(t.boundingSphere).applyMatrix4(e.matrixWorld)}return this.intersectsSphere(Wr)}intersectsSprite(e){Wr.center.set(0,0,0);let t=Ax.distanceTo(e.center);return Wr.radius=.7071067811865476+t,Wr.applyMatrix4(e.matrixWorld),this.intersectsSphere(Wr)}intersectsSphere(e){let t=this.planes,n=e.center,r=-e.radius;for(let s=0;s<6;s++)if(t[s].distanceToPoint(n)<r)return!1;return!0}intersectsBox(e){let t=this.planes;for(let n=0;n<6;n++){let r=t[n];if(hc.x=r.normal.x>0?e.max.x:e.min.x,hc.y=r.normal.y>0?e.max.y:e.min.y,hc.z=r.normal.z>0?e.max.z:e.min.z,r.distanceToPoint(hc)<0)return!1}return!0}containsPoint(e){let t=this.planes;for(let n=0;n<6;n++)if(t[n].distanceToPoint(e)<0)return!1;return!0}clone(){return new this.constructor().copy(this)}};var Ec=class extends Ni{constructor(e){super(),this.isPointsMaterial=!0,this.type="PointsMaterial",this.color=new Je(16777215),this.map=null,this.alphaMap=null,this.size=1,this.sizeAttenuation=!0,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.alphaMap=e.alphaMap,this.size=e.size,this.sizeAttenuation=e.sizeAttenuation,this.fog=e.fog,this}},fp=new Dt,hu=new Uo,uc=new ir,fc=new K,uu=class extends an{constructor(e=new zt,t=new Ec){super(),this.isPoints=!0,this.type="Points",this.geometry=e,this.material=t,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.updateMorphTargets()}copy(e,t){return super.copy(e,t),this.material=Array.isArray(e.material)?e.material.slice():e.material,this.geometry=e.geometry,this}raycast(e,t){let n=this.geometry,r=this.matrixWorld,s=e.params.Points.threshold,c=n.drawRange;if(n.boundingSphere===null&&n.computeBoundingSphere(),uc.copy(n.boundingSphere),uc.applyMatrix4(r),uc.radius+=s,e.ray.intersectsSphere(uc)===!1)return;fp.copy(r).invert(),hu.copy(e.ray).applyMatrix4(fp);let l=s/((this.scale.x+this.scale.y+this.scale.z)/3),u=l*l,h=n.index,f=n.attributes.position;if(h!==null){let m=Math.max(0,c.start),g=Math.min(h.count,c.start+c.count);for(let x=m,b=g;x<b;x++){let y=h.getX(x);fc.fromBufferAttribute(f,y),dp(fc,y,u,r,e,t,this)}}else{let m=Math.max(0,c.start),g=Math.min(f.count,c.start+c.count);for(let x=m,b=g;x<b;x++)fc.fromBufferAttribute(f,x),dp(fc,x,u,r,e,t,this)}}updateMorphTargets(){let t=this.geometry.morphAttributes,n=Object.keys(t);if(n.length>0){let r=t[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let s=0,c=r.length;s<c;s++){let l=r[s].name||String(s);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=s}}}}};function dp(i,e,t,n,r,s,c){let l=hu.distanceSqToPoint(i);if(l<t){let u=new K;hu.closestPointToPoint(i,u),u.applyMatrix4(n);let h=r.ray.origin.distanceTo(u);if(h<r.near||h>r.far)return;s.push({distance:h,distanceToRay:Math.sqrt(l),point:u,index:e,face:null,faceIndex:null,barycoord:null,object:c})}}var Wo=class extends bn{constructor(e,t,n,r,s,c,l,u,h){super(e,t,n,r,s,c,l,u,h),this.isCanvasTexture=!0,this.needsUpdate=!0}},Xo=class extends bn{constructor(e,t,n=Tr,r,s,c,l=Cn,u=Cn,h,p=Os,f=1){if(p!==Os&&p!==$s)throw new Error("DepthTexture format must be either THREE.DepthFormat or THREE.DepthStencilFormat");let m={width:e,height:t,depth:f};super(m,r,s,c,l,u,p,n,h),this.isDepthTexture=!0,this.flipY=!1,this.generateMipmaps=!1,this.compareFunction=null}copy(e){return super.copy(e),this.source=new Bs(Object.assign({},e.image)),this.compareFunction=e.compareFunction,this}toJSON(e){let t=super.toJSON(e);return this.compareFunction!==null&&(t.compareFunction=this.compareFunction),t}},qo=class extends bn{constructor(e=null){super(),this.sourceTexture=e,this.isExternalTexture=!0}copy(e){return super.copy(e),this.sourceTexture=e.sourceTexture,this}};var fu=class i extends zt{constructor(e=1,t=32,n=0,r=Math.PI*2){super(),this.type="CircleGeometry",this.parameters={radius:e,segments:t,thetaStart:n,thetaLength:r},t=Math.max(3,t);let s=[],c=[],l=[],u=[],h=new K,p=new dt;c.push(0,0,0),l.push(0,0,1),u.push(.5,.5);for(let f=0,m=3;f<=t;f++,m+=3){let g=n+f/t*r;h.x=e*Math.cos(g),h.y=e*Math.sin(g),c.push(h.x,h.y,h.z),l.push(0,0,1),p.x=(c[m]/e+1)/2,p.y=(c[m+1]/e+1)/2,u.push(p.x,p.y)}for(let f=1;f<=t;f++)s.push(f,f+1,0);this.setIndex(s),this.setAttribute("position",new lt(c,3)),this.setAttribute("normal",new lt(l,3)),this.setAttribute("uv",new lt(u,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radius,e.segments,e.thetaStart,e.thetaLength)}},Zr=class i extends zt{constructor(e=1,t=1,n=1,r=32,s=1,c=!1,l=0,u=Math.PI*2){super(),this.type="CylinderGeometry",this.parameters={radiusTop:e,radiusBottom:t,height:n,radialSegments:r,heightSegments:s,openEnded:c,thetaStart:l,thetaLength:u};let h=this;r=Math.floor(r),s=Math.floor(s);let p=[],f=[],m=[],g=[],x=0,b=[],y=n/2,v=0;T(),c===!1&&(e>0&&w(!0),t>0&&w(!1)),this.setIndex(p),this.setAttribute("position",new lt(f,3)),this.setAttribute("normal",new lt(m,3)),this.setAttribute("uv",new lt(g,2));function T(){let M=new K,R=new K,C=0,O=(t-e)/n;for(let F=0;F<=s;F++){let P=[],A=F/s,B=A*(t-e)+e;for(let U=0;U<=r;U++){let H=U/r,W=H*u+l,Y=Math.sin(W),q=Math.cos(W);R.x=B*Y,R.y=-A*n+y,R.z=B*q,f.push(R.x,R.y,R.z),M.set(Y,O,q).normalize(),m.push(M.x,M.y,M.z),g.push(H,1-A),P.push(x++)}b.push(P)}for(let F=0;F<r;F++)for(let P=0;P<s;P++){let A=b[P][F],B=b[P+1][F],U=b[P+1][F+1],H=b[P][F+1];(e>0||P!==0)&&(p.push(A,B,H),C+=3),(t>0||P!==s-1)&&(p.push(B,U,H),C+=3)}h.addGroup(v,C,0),v+=C}function w(M){let R=x,C=new dt,O=new K,F=0,P=M===!0?e:t,A=M===!0?1:-1;for(let U=1;U<=r;U++)f.push(0,y*A,0),m.push(0,A,0),g.push(.5,.5),x++;let B=x;for(let U=0;U<=r;U++){let W=U/r*u+l,Y=Math.cos(W),q=Math.sin(W);O.x=P*q,O.y=y*A,O.z=P*Y,f.push(O.x,O.y,O.z),m.push(0,A,0),C.x=Y*.5+.5,C.y=q*.5*A+.5,g.push(C.x,C.y),x++}for(let U=0;U<r;U++){let H=R+U,W=B+U;M===!0?p.push(W,W+1,H):p.push(W+1,W,H),F+=3}h.addGroup(v,F,M===!0?1:2),v+=F}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radiusTop,e.radiusBottom,e.height,e.radialSegments,e.heightSegments,e.openEnded,e.thetaStart,e.thetaLength)}},$o=class i extends Zr{constructor(e=1,t=1,n=32,r=1,s=!1,c=0,l=Math.PI*2){super(0,e,t,n,r,s,c,l),this.type="ConeGeometry",this.parameters={radius:e,height:t,radialSegments:n,heightSegments:r,openEnded:s,thetaStart:c,thetaLength:l}}static fromJSON(e){return new i(e.radius,e.height,e.radialSegments,e.heightSegments,e.openEnded,e.thetaStart,e.thetaLength)}},Yo=class i extends zt{constructor(e=[],t=[],n=1,r=0){super(),this.type="PolyhedronGeometry",this.parameters={vertices:e,indices:t,radius:n,detail:r};let s=[],c=[];l(r),h(n),p(),this.setAttribute("position",new lt(s,3)),this.setAttribute("normal",new lt(s.slice(),3)),this.setAttribute("uv",new lt(c,2)),r===0?this.computeVertexNormals():this.normalizeNormals();function l(T){let w=new K,M=new K,R=new K;for(let C=0;C<t.length;C+=3)g(t[C+0],w),g(t[C+1],M),g(t[C+2],R),u(w,M,R,T)}function u(T,w,M,R){let C=R+1,O=[];for(let F=0;F<=C;F++){O[F]=[];let P=T.clone().lerp(M,F/C),A=w.clone().lerp(M,F/C),B=C-F;for(let U=0;U<=B;U++)U===0&&F===C?O[F][U]=P:O[F][U]=P.clone().lerp(A,U/B)}for(let F=0;F<C;F++)for(let P=0;P<2*(C-F)-1;P++){let A=Math.floor(P/2);P%2===0?(m(O[F][A+1]),m(O[F+1][A]),m(O[F][A])):(m(O[F][A+1]),m(O[F+1][A+1]),m(O[F+1][A]))}}function h(T){let w=new K;for(let M=0;M<s.length;M+=3)w.x=s[M+0],w.y=s[M+1],w.z=s[M+2],w.normalize().multiplyScalar(T),s[M+0]=w.x,s[M+1]=w.y,s[M+2]=w.z}function p(){let T=new K;for(let w=0;w<s.length;w+=3){T.x=s[w+0],T.y=s[w+1],T.z=s[w+2];let M=y(T)/2/Math.PI+.5,R=v(T)/Math.PI+.5;c.push(M,1-R)}x(),f()}function f(){for(let T=0;T<c.length;T+=6){let w=c[T+0],M=c[T+2],R=c[T+4],C=Math.max(w,M,R),O=Math.min(w,M,R);C>.9&&O<.1&&(w<.2&&(c[T+0]+=1),M<.2&&(c[T+2]+=1),R<.2&&(c[T+4]+=1))}}function m(T){s.push(T.x,T.y,T.z)}function g(T,w){let M=T*3;w.x=e[M+0],w.y=e[M+1],w.z=e[M+2]}function x(){let T=new K,w=new K,M=new K,R=new K,C=new dt,O=new dt,F=new dt;for(let P=0,A=0;P<s.length;P+=9,A+=6){T.set(s[P+0],s[P+1],s[P+2]),w.set(s[P+3],s[P+4],s[P+5]),M.set(s[P+6],s[P+7],s[P+8]),C.set(c[A+0],c[A+1]),O.set(c[A+2],c[A+3]),F.set(c[A+4],c[A+5]),R.copy(T).add(w).add(M).divideScalar(3);let B=y(R);b(C,A+0,T,B),b(O,A+2,w,B),b(F,A+4,M,B)}}function b(T,w,M,R){R<0&&T.x===1&&(c[w]=T.x-1),M.x===0&&M.z===0&&(c[w]=R/2/Math.PI+.5)}function y(T){return Math.atan2(T.z,-T.x)}function v(T){return Math.atan2(-T.y,Math.sqrt(T.x*T.x+T.z*T.z))}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.vertices,e.indices,e.radius,e.details)}},Zo=class i extends Yo{constructor(e=1,t=0){let n=(1+Math.sqrt(5))/2,r=1/n,s=[-1,-1,-1,-1,-1,1,-1,1,-1,-1,1,1,1,-1,-1,1,-1,1,1,1,-1,1,1,1,0,-r,-n,0,-r,n,0,r,-n,0,r,n,-r,-n,0,-r,n,0,r,-n,0,r,n,0,-n,0,-r,n,0,-r,-n,0,r,n,0,r],c=[3,11,7,3,7,15,3,15,13,7,19,17,7,17,6,7,6,15,17,4,8,17,8,10,17,10,6,8,0,16,8,16,2,8,2,10,0,12,1,0,1,18,0,18,16,6,10,2,6,2,13,6,13,15,2,16,18,2,18,3,2,3,13,18,1,9,18,9,11,18,11,3,4,14,12,4,12,0,4,0,8,11,9,5,11,5,19,11,19,7,19,5,14,19,14,4,19,4,17,1,12,14,1,14,5,1,5,9];super(s,c,e,t),this.type="DodecahedronGeometry",this.parameters={radius:e,detail:t}}static fromJSON(e){return new i(e.radius,e.detail)}};var Jo=class i extends Yo{constructor(e=1,t=0){let n=(1+Math.sqrt(5))/2,r=[-1,n,0,1,n,0,-1,-n,0,1,-n,0,0,-1,n,0,1,n,0,-1,-n,0,1,-n,n,0,-1,n,0,1,-n,0,-1,-n,0,1],s=[0,11,5,0,5,1,0,1,7,0,7,10,0,10,11,1,5,9,5,11,4,11,10,2,10,7,6,7,1,8,3,9,4,3,4,2,3,2,6,3,6,8,3,8,9,4,9,5,2,4,11,6,2,10,8,6,7,9,8,1];super(r,s,e,t),this.type="IcosahedronGeometry",this.parameters={radius:e,detail:t}}static fromJSON(e){return new i(e.radius,e.detail)}};var Mr=class i extends zt{constructor(e=1,t=1,n=1,r=1){super(),this.type="PlaneGeometry",this.parameters={width:e,height:t,widthSegments:n,heightSegments:r};let s=e/2,c=t/2,l=Math.floor(n),u=Math.floor(r),h=l+1,p=u+1,f=e/l,m=t/u,g=[],x=[],b=[],y=[];for(let v=0;v<p;v++){let T=v*m-c;for(let w=0;w<h;w++){let M=w*f-s;x.push(M,-T,0),b.push(0,0,1),y.push(w/l),y.push(1-v/u)}}for(let v=0;v<u;v++)for(let T=0;T<l;T++){let w=T+h*v,M=T+h*(v+1),R=T+1+h*(v+1),C=T+1+h*v;g.push(w,M,C),g.push(M,R,C)}this.setIndex(g),this.setAttribute("position",new lt(x,3)),this.setAttribute("normal",new lt(b,3)),this.setAttribute("uv",new lt(y,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.width,e.height,e.widthSegments,e.heightSegments)}},du=class i extends zt{constructor(e=.5,t=1,n=32,r=1,s=0,c=Math.PI*2){super(),this.type="RingGeometry",this.parameters={innerRadius:e,outerRadius:t,thetaSegments:n,phiSegments:r,thetaStart:s,thetaLength:c},n=Math.max(3,n),r=Math.max(1,r);let l=[],u=[],h=[],p=[],f=e,m=(t-e)/r,g=new K,x=new dt;for(let b=0;b<=r;b++){for(let y=0;y<=n;y++){let v=s+y/n*c;g.x=f*Math.cos(v),g.y=f*Math.sin(v),u.push(g.x,g.y,g.z),h.push(0,0,1),x.x=(g.x/t+1)/2,x.y=(g.y/t+1)/2,p.push(x.x,x.y)}f+=m}for(let b=0;b<r;b++){let y=b*(n+1);for(let v=0;v<n;v++){let T=v+y,w=T,M=T+n+1,R=T+n+2,C=T+1;l.push(w,M,C),l.push(M,R,C)}}this.setIndex(l),this.setAttribute("position",new lt(u,3)),this.setAttribute("normal",new lt(h,3)),this.setAttribute("uv",new lt(p,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.innerRadius,e.outerRadius,e.thetaSegments,e.phiSegments,e.thetaStart,e.thetaLength)}};var jo=class i extends zt{constructor(e=1,t=32,n=16,r=0,s=Math.PI*2,c=0,l=Math.PI){super(),this.type="SphereGeometry",this.parameters={radius:e,widthSegments:t,heightSegments:n,phiStart:r,phiLength:s,thetaStart:c,thetaLength:l},t=Math.max(3,Math.floor(t)),n=Math.max(2,Math.floor(n));let u=Math.min(c+l,Math.PI),h=0,p=[],f=new K,m=new K,g=[],x=[],b=[],y=[];for(let v=0;v<=n;v++){let T=[],w=v/n,M=0;v===0&&c===0?M=.5/t:v===n&&u===Math.PI&&(M=-.5/t);for(let R=0;R<=t;R++){let C=R/t;f.x=-e*Math.cos(r+C*s)*Math.sin(c+w*l),f.y=e*Math.cos(c+w*l),f.z=e*Math.sin(r+C*s)*Math.sin(c+w*l),x.push(f.x,f.y,f.z),m.copy(f).normalize(),b.push(m.x,m.y,m.z),y.push(C+M,1-w),T.push(h++)}p.push(T)}for(let v=0;v<n;v++)for(let T=0;T<t;T++){let w=p[v][T+1],M=p[v][T],R=p[v+1][T],C=p[v+1][T+1];(v!==0||c>0)&&g.push(w,M,C),(v!==n-1||u<Math.PI)&&g.push(M,R,C)}this.setIndex(g),this.setAttribute("position",new lt(x,3)),this.setAttribute("normal",new lt(b,3)),this.setAttribute("uv",new lt(y,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radius,e.widthSegments,e.heightSegments,e.phiStart,e.phiLength,e.thetaStart,e.thetaLength)}};var pu=class i extends zt{constructor(e=1,t=.4,n=12,r=48,s=Math.PI*2){super(),this.type="TorusGeometry",this.parameters={radius:e,tube:t,radialSegments:n,tubularSegments:r,arc:s},n=Math.floor(n),r=Math.floor(r);let c=[],l=[],u=[],h=[],p=new K,f=new K,m=new K;for(let g=0;g<=n;g++)for(let x=0;x<=r;x++){let b=x/r*s,y=g/n*Math.PI*2;f.x=(e+t*Math.cos(y))*Math.cos(b),f.y=(e+t*Math.cos(y))*Math.sin(b),f.z=t*Math.sin(y),l.push(f.x,f.y,f.z),p.x=e*Math.cos(b),p.y=e*Math.sin(b),m.subVectors(f,p).normalize(),u.push(m.x,m.y,m.z),h.push(x/r),h.push(g/n)}for(let g=1;g<=n;g++)for(let x=1;x<=r;x++){let b=(r+1)*g+x-1,y=(r+1)*(g-1)+x-1,v=(r+1)*(g-1)+x,T=(r+1)*g+x;c.push(b,y,T),c.push(y,v,T)}this.setIndex(c),this.setAttribute("position",new lt(l,3)),this.setAttribute("normal",new lt(u,3)),this.setAttribute("uv",new lt(h,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radius,e.tube,e.radialSegments,e.tubularSegments,e.arc)}};var mu=class extends Ni{constructor(e){super(),this.isMeshStandardMaterial=!0,this.type="MeshStandardMaterial",this.defines={STANDARD:""},this.color=new Je(16777215),this.roughness=1,this.metalness=0,this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new Je(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=Il,this.normalScale=new dt(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.roughnessMap=null,this.metalnessMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Mn,this.envMapIntensity=1,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.defines={STANDARD:""},this.color.copy(e.color),this.roughness=e.roughness,this.metalness=e.metalness,this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.emissive.copy(e.emissive),this.emissiveMap=e.emissiveMap,this.emissiveIntensity=e.emissiveIntensity,this.bumpMap=e.bumpMap,this.bumpScale=e.bumpScale,this.normalMap=e.normalMap,this.normalMapType=e.normalMapType,this.normalScale.copy(e.normalScale),this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.roughnessMap=e.roughnessMap,this.metalnessMap=e.metalnessMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.envMapIntensity=e.envMapIntensity,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.flatShading=e.flatShading,this.fog=e.fog,this}};var di=class extends Ni{constructor(e){super(),this.isMeshLambertMaterial=!0,this.type="MeshLambertMaterial",this.color=new Je(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new Je(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=Il,this.normalScale=new dt(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Mn,this.combine=qc,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.emissive.copy(e.emissive),this.emissiveMap=e.emissiveMap,this.emissiveIntensity=e.emissiveIntensity,this.bumpMap=e.bumpMap,this.bumpScale=e.bumpScale,this.normalMap=e.normalMap,this.normalMapType=e.normalMapType,this.normalScale.copy(e.normalScale),this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.specularMap=e.specularMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.combine=e.combine,this.reflectivity=e.reflectivity,this.refractionRatio=e.refractionRatio,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.flatShading=e.flatShading,this.fog=e.fog,this}},Tc=class extends Ni{constructor(e){super(),this.isMeshDepthMaterial=!0,this.type="MeshDepthMaterial",this.depthPacking=Yp,this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.wireframe=!1,this.wireframeLinewidth=1,this.setValues(e)}copy(e){return super.copy(e),this.depthPacking=e.depthPacking,this.map=e.map,this.alphaMap=e.alphaMap,this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this}},Ac=class extends Ni{constructor(e){super(),this.isMeshDistanceMaterial=!0,this.type="MeshDistanceMaterial",this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.setValues(e)}copy(e){return super.copy(e),this.map=e.map,this.alphaMap=e.alphaMap,this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this}};function dc(i,e){return!i||i.constructor===e?i:typeof e.BYTES_PER_ELEMENT=="number"?new e(i):Array.prototype.slice.call(i)}function Cx(i){return ArrayBuffer.isView(i)&&!(i instanceof DataView)}var Jr=class{constructor(e,t,n,r){this.parameterPositions=e,this._cachedIndex=0,this.resultBuffer=r!==void 0?r:new t.constructor(n),this.sampleValues=t,this.valueSize=n,this.settings=null,this.DefaultSettings_={}}evaluate(e){let t=this.parameterPositions,n=this._cachedIndex,r=t[n],s=t[n-1];e:{t:{let c;n:{i:if(!(e<r)){for(let l=n+2;;){if(r===void 0){if(e<s)break i;return n=t.length,this._cachedIndex=n,this.copySampleValue_(n-1)}if(n===l)break;if(s=r,r=t[++n],e<r)break t}c=t.length;break n}if(!(e>=s)){let l=t[1];e<l&&(n=2,s=l);for(let u=n-2;;){if(s===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(n===u)break;if(r=s,s=t[--n-1],e>=s)break t}c=n,n=0;break n}break e}for(;n<c;){let l=n+c>>>1;e<t[l]?c=l:n=l+1}if(r=t[n],s=t[n-1],s===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(r===void 0)return n=t.length,this._cachedIndex=n,this.copySampleValue_(n-1)}this._cachedIndex=n,this.intervalChanged_(n,s,r)}return this.interpolate_(n,s,e,r)}getSettings_(){return this.settings||this.DefaultSettings_}copySampleValue_(e){let t=this.resultBuffer,n=this.sampleValues,r=this.valueSize,s=e*r;for(let c=0;c!==r;++c)t[c]=n[s+c];return t}interpolate_(){throw new Error("call to abstract method")}intervalChanged_(){}},Cc=class extends Jr{constructor(e,t,n,r){super(e,t,n,r),this._weightPrev=-0,this._offsetPrev=-0,this._weightNext=-0,this._offsetNext=-0,this.DefaultSettings_={endingStart:ru,endingEnd:ru}}intervalChanged_(e,t,n){let r=this.parameterPositions,s=e-2,c=e+1,l=r[s],u=r[c];if(l===void 0)switch(this.getSettings_().endingStart){case su:s=e,l=2*t-n;break;case ou:s=r.length-2,l=t+r[s]-r[s+1];break;default:s=e,l=n}if(u===void 0)switch(this.getSettings_().endingEnd){case su:c=e,u=2*n-t;break;case ou:c=1,u=n+r[1]-r[0];break;default:c=e-1,u=t}let h=(n-t)*.5,p=this.valueSize;this._weightPrev=h/(t-l),this._weightNext=h/(u-n),this._offsetPrev=s*p,this._offsetNext=c*p}interpolate_(e,t,n,r){let s=this.resultBuffer,c=this.sampleValues,l=this.valueSize,u=e*l,h=u-l,p=this._offsetPrev,f=this._offsetNext,m=this._weightPrev,g=this._weightNext,x=(n-t)/(r-t),b=x*x,y=b*x,v=-m*y+2*m*b-m*x,T=(1+m)*y+(-1.5-2*m)*b+(-.5+m)*x+1,w=(-1-g)*y+(1.5+g)*b+.5*x,M=g*y-g*b;for(let R=0;R!==l;++R)s[R]=v*c[p+R]+T*c[h+R]+w*c[u+R]+M*c[f+R];return s}},Rc=class extends Jr{constructor(e,t,n,r){super(e,t,n,r)}interpolate_(e,t,n,r){let s=this.resultBuffer,c=this.sampleValues,l=this.valueSize,u=e*l,h=u-l,p=(n-t)/(r-t),f=1-p;for(let m=0;m!==l;++m)s[m]=c[h+m]*f+c[u+m]*p;return s}},Pc=class extends Jr{constructor(e,t,n,r){super(e,t,n,r)}interpolate_(e){return this.copySampleValue_(e-1)}},zn=class{constructor(e,t,n,r){if(e===void 0)throw new Error("THREE.KeyframeTrack: track name is undefined");if(t===void 0||t.length===0)throw new Error("THREE.KeyframeTrack: no keyframes in track named "+e);this.name=e,this.times=dc(t,this.TimeBufferType),this.values=dc(n,this.ValueBufferType),this.setInterpolation(r||this.DefaultInterpolation)}static toJSON(e){let t=e.constructor,n;if(t.toJSON!==this.toJSON)n=t.toJSON(e);else{n={name:e.name,times:dc(e.times,Array),values:dc(e.values,Array)};let r=e.getInterpolation();r!==e.DefaultInterpolation&&(n.interpolation=r)}return n.type=e.ValueTypeName,n}InterpolantFactoryMethodDiscrete(e){return new Pc(this.times,this.values,this.getValueSize(),e)}InterpolantFactoryMethodLinear(e){return new Rc(this.times,this.values,this.getValueSize(),e)}InterpolantFactoryMethodSmooth(e){return new Cc(this.times,this.values,this.getValueSize(),e)}setInterpolation(e){let t;switch(e){case Po:t=this.InterpolantFactoryMethodDiscrete;break;case vc:t=this.InterpolantFactoryMethodLinear;break;case pc:t=this.InterpolantFactoryMethodSmooth;break}if(t===void 0){let n="unsupported interpolation for "+this.ValueTypeName+" keyframe track named "+this.name;if(this.createInterpolant===void 0)if(e!==this.DefaultInterpolation)this.setInterpolation(this.DefaultInterpolation);else throw new Error(n);return console.warn("THREE.KeyframeTrack:",n),this}return this.createInterpolant=t,this}getInterpolation(){switch(this.createInterpolant){case this.InterpolantFactoryMethodDiscrete:return Po;case this.InterpolantFactoryMethodLinear:return vc;case this.InterpolantFactoryMethodSmooth:return pc}}getValueSize(){return this.values.length/this.times.length}shift(e){if(e!==0){let t=this.times;for(let n=0,r=t.length;n!==r;++n)t[n]+=e}return this}scale(e){if(e!==1){let t=this.times;for(let n=0,r=t.length;n!==r;++n)t[n]*=e}return this}trim(e,t){let n=this.times,r=n.length,s=0,c=r-1;for(;s!==r&&n[s]<e;)++s;for(;c!==-1&&n[c]>t;)--c;if(++c,s!==0||c!==r){s>=c&&(c=Math.max(c,1),s=c-1);let l=this.getValueSize();this.times=n.slice(s,c),this.values=this.values.slice(s*l,c*l)}return this}validate(){let e=!0,t=this.getValueSize();t-Math.floor(t)!==0&&(console.error("THREE.KeyframeTrack: Invalid value size in track.",this),e=!1);let n=this.times,r=this.values,s=n.length;s===0&&(console.error("THREE.KeyframeTrack: Track is empty.",this),e=!1);let c=null;for(let l=0;l!==s;l++){let u=n[l];if(typeof u=="number"&&isNaN(u)){console.error("THREE.KeyframeTrack: Time is not a valid number.",this,l,u),e=!1;break}if(c!==null&&c>u){console.error("THREE.KeyframeTrack: Out of order keys.",this,l,u,c),e=!1;break}c=u}if(r!==void 0&&Cx(r))for(let l=0,u=r.length;l!==u;++l){let h=r[l];if(isNaN(h)){console.error("THREE.KeyframeTrack: Value is not a valid number.",this,l,h),e=!1;break}}return e}optimize(){let e=this.times.slice(),t=this.values.slice(),n=this.getValueSize(),r=this.getInterpolation()===pc,s=e.length-1,c=1;for(let l=1;l<s;++l){let u=!1,h=e[l],p=e[l+1];if(h!==p&&(l!==1||h!==e[0]))if(r)u=!0;else{let f=l*n,m=f-n,g=f+n;for(let x=0;x!==n;++x){let b=t[f+x];if(b!==t[m+x]||b!==t[g+x]){u=!0;break}}}if(u){if(l!==c){e[c]=e[l];let f=l*n,m=c*n;for(let g=0;g!==n;++g)t[m+g]=t[f+g]}++c}}if(s>0){e[c]=e[s];for(let l=s*n,u=c*n,h=0;h!==n;++h)t[u+h]=t[l+h];++c}return c!==e.length?(this.times=e.slice(0,c),this.values=t.slice(0,c*n)):(this.times=e,this.values=t),this}clone(){let e=this.times.slice(),t=this.values.slice(),n=this.constructor,r=new n(this.name,e,t);return r.createInterpolant=this.createInterpolant,r}};zn.prototype.ValueTypeName="";zn.prototype.TimeBufferType=Float32Array;zn.prototype.ValueBufferType=Float32Array;zn.prototype.DefaultInterpolation=vc;var wr=class extends zn{constructor(e,t,n){super(e,t,n)}};wr.prototype.ValueTypeName="bool";wr.prototype.ValueBufferType=Array;wr.prototype.DefaultInterpolation=Po;wr.prototype.InterpolantFactoryMethodLinear=void 0;wr.prototype.InterpolantFactoryMethodSmooth=void 0;var Ic=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}};Ic.prototype.ValueTypeName="color";var Dc=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}};Dc.prototype.ValueTypeName="number";var Fc=class extends Jr{constructor(e,t,n,r){super(e,t,n,r)}interpolate_(e,t,n,r){let s=this.resultBuffer,c=this.sampleValues,l=this.valueSize,u=(n-t)/(r-t),h=e*l;for(let p=h+l;h!==p;h+=4)Kn.slerpFlat(s,0,c,h-l,c,h,u);return s}},Ko=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}InterpolantFactoryMethodLinear(e){return new Fc(this.times,this.values,this.getValueSize(),e)}};Ko.prototype.ValueTypeName="quaternion";Ko.prototype.InterpolantFactoryMethodSmooth=void 0;var Er=class extends zn{constructor(e,t,n){super(e,t,n)}};Er.prototype.ValueTypeName="string";Er.prototype.ValueBufferType=Array;Er.prototype.DefaultInterpolation=Po;Er.prototype.InterpolantFactoryMethodLinear=void 0;Er.prototype.InterpolantFactoryMethodSmooth=void 0;var Lc=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}};Lc.prototype.ValueTypeName="vector";var Uc=class{constructor(e,t,n){let r=this,s=!1,c=0,l=0,u,h=[];this.onStart=void 0,this.onLoad=e,this.onProgress=t,this.onError=n,this.abortController=new AbortController,this.itemStart=function(p){l++,s===!1&&r.onStart!==void 0&&r.onStart(p,c,l),s=!0},this.itemEnd=function(p){c++,r.onProgress!==void 0&&r.onProgress(p,c,l),c===l&&(s=!1,r.onLoad!==void 0&&r.onLoad())},this.itemError=function(p){r.onError!==void 0&&r.onError(p)},this.resolveURL=function(p){return u?u(p):p},this.setURLModifier=function(p){return u=p,this},this.addHandler=function(p,f){return h.push(p,f),this},this.removeHandler=function(p){let f=h.indexOf(p);return f!==-1&&h.splice(f,2),this},this.getHandler=function(p){for(let f=0,m=h.length;f<m;f+=2){let g=h[f],x=h[f+1];if(g.global&&(g.lastIndex=0),g.test(p))return x}return null},this.abort=function(){return this.abortController.abort(),this.abortController=new AbortController,this}}},cm=new Uc,Nc=class{constructor(e){this.manager=e!==void 0?e:cm,this.crossOrigin="anonymous",this.withCredentials=!1,this.path="",this.resourcePath="",this.requestHeader={}}load(){}loadAsync(e,t){let n=this;return new Promise(function(r,s){n.load(e,r,t,s)})}parse(){}setCrossOrigin(e){return this.crossOrigin=e,this}setWithCredentials(e){return this.withCredentials=e,this}setPath(e){return this.path=e,this}setResourcePath(e){return this.resourcePath=e,this}setRequestHeader(e){return this.requestHeader=e,this}abort(){return this}};Nc.DEFAULT_MATERIAL_NAME="__DEFAULT";var Gs=class extends an{constructor(e,t=1){super(),this.isLight=!0,this.type="Light",this.color=new Je(e),this.intensity=t}dispose(){}copy(e,t){return super.copy(e,t),this.color.copy(e.color),this.intensity=e.intensity,this}toJSON(e){let t=super.toJSON(e);return t.object.color=this.color.getHex(),t.object.intensity=this.intensity,this.groundColor!==void 0&&(t.object.groundColor=this.groundColor.getHex()),this.distance!==void 0&&(t.object.distance=this.distance),this.angle!==void 0&&(t.object.angle=this.angle),this.decay!==void 0&&(t.object.decay=this.decay),this.penumbra!==void 0&&(t.object.penumbra=this.penumbra),this.shadow!==void 0&&(t.object.shadow=this.shadow.toJSON()),this.target!==void 0&&(t.object.target=this.target.uuid),t}},Qo=class extends Gs{constructor(e,t,n){super(e,n),this.isHemisphereLight=!0,this.type="HemisphereLight",this.position.copy(an.DEFAULT_UP),this.updateMatrix(),this.groundColor=new Je(t)}copy(e,t){return super.copy(e,t),this.groundColor.copy(e.groundColor),this}},nu=new Dt,pp=new K,mp=new K,Oc=class{constructor(e){this.camera=e,this.intensity=1,this.bias=0,this.normalBias=0,this.radius=1,this.blurSamples=8,this.mapSize=new dt(512,512),this.mapType=pi,this.map=null,this.mapPass=null,this.matrix=new Dt,this.autoUpdate=!0,this.needsUpdate=!1,this._frustum=new Hs,this._frameExtents=new dt(1,1),this._viewportCount=1,this._viewports=[new Pt(0,0,1,1)]}getViewportCount(){return this._viewportCount}getFrustum(){return this._frustum}updateMatrices(e){let t=this.camera,n=this.matrix;pp.setFromMatrixPosition(e.matrixWorld),t.position.copy(pp),mp.setFromMatrixPosition(e.target.matrixWorld),t.lookAt(mp),t.updateMatrixWorld(),nu.multiplyMatrices(t.projectionMatrix,t.matrixWorldInverse),this._frustum.setFromProjectionMatrix(nu,t.coordinateSystem,t.reversedDepth),t.reversedDepth?n.set(.5,0,0,.5,0,.5,0,.5,0,0,1,0,0,0,0,1):n.set(.5,0,0,.5,0,.5,0,.5,0,0,.5,.5,0,0,0,1),n.multiply(nu)}getViewport(e){return this._viewports[e]}getFrameExtents(){return this._frameExtents}dispose(){this.map&&this.map.dispose(),this.mapPass&&this.mapPass.dispose()}copy(e){return this.camera=e.camera.clone(),this.intensity=e.intensity,this.bias=e.bias,this.radius=e.radius,this.autoUpdate=e.autoUpdate,this.needsUpdate=e.needsUpdate,this.normalBias=e.normalBias,this.blurSamples=e.blurSamples,this.mapSize.copy(e.mapSize),this}clone(){return new this.constructor().copy(this)}toJSON(){let e={};return this.intensity!==1&&(e.intensity=this.intensity),this.bias!==0&&(e.bias=this.bias),this.normalBias!==0&&(e.normalBias=this.normalBias),this.radius!==1&&(e.radius=this.radius),(this.mapSize.x!==512||this.mapSize.y!==512)&&(e.mapSize=this.mapSize.toArray()),e.camera=this.camera.toJSON(!1).object,delete e.camera.matrix,e}};var gp=new Dt,Ro=new K,iu=new K,gu=class extends Oc{constructor(){super(new Sn(90,1,.5,500)),this.isPointLightShadow=!0,this._frameExtents=new dt(4,2),this._viewportCount=6,this._viewports=[new Pt(2,1,1,1),new Pt(0,1,1,1),new Pt(3,1,1,1),new Pt(1,1,1,1),new Pt(3,0,1,1),new Pt(1,0,1,1)],this._cubeDirections=[new K(1,0,0),new K(-1,0,0),new K(0,0,1),new K(0,0,-1),new K(0,1,0),new K(0,-1,0)],this._cubeUps=[new K(0,1,0),new K(0,1,0),new K(0,1,0),new K(0,1,0),new K(0,0,1),new K(0,0,-1)]}updateMatrices(e,t=0){let n=this.camera,r=this.matrix,s=e.distance||n.far;s!==n.far&&(n.far=s,n.updateProjectionMatrix()),Ro.setFromMatrixPosition(e.matrixWorld),n.position.copy(Ro),iu.copy(n.position),iu.add(this._cubeDirections[t]),n.up.copy(this._cubeUps[t]),n.lookAt(iu),n.updateMatrixWorld(),r.makeTranslation(-Ro.x,-Ro.y,-Ro.z),gp.multiplyMatrices(n.projectionMatrix,n.matrixWorldInverse),this._frustum.setFromProjectionMatrix(gp,n.coordinateSystem,n.reversedDepth)}},_u=class extends Gs{constructor(e,t,n=0,r=2){super(e,t),this.isPointLight=!0,this.type="PointLight",this.distance=n,this.decay=r,this.shadow=new gu}get power(){return this.intensity*4*Math.PI}set power(e){this.intensity=e/(4*Math.PI)}dispose(){this.shadow.dispose()}copy(e,t){return super.copy(e,t),this.distance=e.distance,this.decay=e.decay,this.shadow=e.shadow.clone(),this}},ea=class extends Bo{constructor(e=-1,t=1,n=1,r=-1,s=.1,c=2e3){super(),this.isOrthographicCamera=!0,this.type="OrthographicCamera",this.zoom=1,this.view=null,this.left=e,this.right=t,this.top=n,this.bottom=r,this.near=s,this.far=c,this.updateProjectionMatrix()}copy(e,t){return super.copy(e,t),this.left=e.left,this.right=e.right,this.top=e.top,this.bottom=e.bottom,this.near=e.near,this.far=e.far,this.zoom=e.zoom,this.view=e.view===null?null:Object.assign({},e.view),this}setViewOffset(e,t,n,r,s,c){this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=e,this.view.fullHeight=t,this.view.offsetX=n,this.view.offsetY=r,this.view.width=s,this.view.height=c,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let e=(this.right-this.left)/(2*this.zoom),t=(this.top-this.bottom)/(2*this.zoom),n=(this.right+this.left)/2,r=(this.top+this.bottom)/2,s=n-e,c=n+e,l=r+t,u=r-t;if(this.view!==null&&this.view.enabled){let h=(this.right-this.left)/this.view.fullWidth/this.zoom,p=(this.top-this.bottom)/this.view.fullHeight/this.zoom;s+=h*this.view.offsetX,c=s+h*this.view.width,l-=p*this.view.offsetY,u=l-p*this.view.height}this.projectionMatrix.makeOrthographic(s,c,l,u,this.near,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(e){let t=super.toJSON(e);return t.object.zoom=this.zoom,t.object.left=this.left,t.object.right=this.right,t.object.top=this.top,t.object.bottom=this.bottom,t.object.near=this.near,t.object.far=this.far,this.view!==null&&(t.object.view=Object.assign({},this.view)),t}},vu=class extends Oc{constructor(){super(new ea(-5,5,5,-5,.5,500)),this.isDirectionalLightShadow=!0}},ta=class extends Gs{constructor(e,t){super(e,t),this.isDirectionalLight=!0,this.type="DirectionalLight",this.position.copy(an.DEFAULT_UP),this.updateMatrix(),this.target=new an,this.shadow=new vu}dispose(){this.shadow.dispose()}copy(e){return super.copy(e),this.target=e.target.clone(),this.shadow=e.shadow.clone(),this}};var kc=class extends Sn{constructor(e=[]){super(),this.isArrayCamera=!0,this.isMultiViewCamera=!1,this.cameras=e}};var Ou="\\[\\]\\.:\\/",Rx=new RegExp("["+Ou+"]","g"),ku="[^"+Ou+"]",Px="[^"+Ou.replace("\\.","")+"]",Ix=/((?:WC+[\/:])*)/.source.replace("WC",ku),Dx=/(WCOD+)?/.source.replace("WCOD",Px),Fx=/(?:\.(WC+)(?:\[(.+)\])?)?/.source.replace("WC",ku),Lx=/\.(WC+)(?:\[(.+)\])?/.source.replace("WC",ku),Ux=new RegExp("^"+Ix+Dx+Fx+Lx+"$"),Nx=["material","materials","bones","map"],yu=class{constructor(e,t,n){let r=n||Ot.parseTrackName(t);this._targetGroup=e,this._bindings=e.subscribe_(t,r)}getValue(e,t){this.bind();let n=this._targetGroup.nCachedObjects_,r=this._bindings[n];r!==void 0&&r.getValue(e,t)}setValue(e,t){let n=this._bindings;for(let r=this._targetGroup.nCachedObjects_,s=n.length;r!==s;++r)n[r].setValue(e,t)}bind(){let e=this._bindings;for(let t=this._targetGroup.nCachedObjects_,n=e.length;t!==n;++t)e[t].bind()}unbind(){let e=this._bindings;for(let t=this._targetGroup.nCachedObjects_,n=e.length;t!==n;++t)e[t].unbind()}},Ot=class i{constructor(e,t,n){this.path=t,this.parsedPath=n||i.parseTrackName(t),this.node=i.findNode(e,this.parsedPath.nodeName),this.rootNode=e,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}static create(e,t,n){return e&&e.isAnimationObjectGroup?new i.Composite(e,t,n):new i(e,t,n)}static sanitizeNodeName(e){return e.replace(/\s/g,"_").replace(Rx,"")}static parseTrackName(e){let t=Ux.exec(e);if(t===null)throw new Error("PropertyBinding: Cannot parse trackName: "+e);let n={nodeName:t[2],objectName:t[3],objectIndex:t[4],propertyName:t[5],propertyIndex:t[6]},r=n.nodeName&&n.nodeName.lastIndexOf(".");if(r!==void 0&&r!==-1){let s=n.nodeName.substring(r+1);Nx.indexOf(s)!==-1&&(n.nodeName=n.nodeName.substring(0,r),n.objectName=s)}if(n.propertyName===null||n.propertyName.length===0)throw new Error("PropertyBinding: can not parse propertyName from trackName: "+e);return n}static findNode(e,t){if(t===void 0||t===""||t==="."||t===-1||t===e.name||t===e.uuid)return e;if(e.skeleton){let n=e.skeleton.getBoneByName(t);if(n!==void 0)return n}if(e.children){let n=function(s){for(let c=0;c<s.length;c++){let l=s[c];if(l.name===t||l.uuid===t)return l;let u=n(l.children);if(u)return u}return null},r=n(e.children);if(r)return r}return null}_getValue_unavailable(){}_setValue_unavailable(){}_getValue_direct(e,t){e[t]=this.targetObject[this.propertyName]}_getValue_array(e,t){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)e[t++]=n[r]}_getValue_arrayElement(e,t){e[t]=this.resolvedProperty[this.propertyIndex]}_getValue_toArray(e,t){this.resolvedProperty.toArray(e,t)}_setValue_direct(e,t){this.targetObject[this.propertyName]=e[t]}_setValue_direct_setNeedsUpdate(e,t){this.targetObject[this.propertyName]=e[t],this.targetObject.needsUpdate=!0}_setValue_direct_setMatrixWorldNeedsUpdate(e,t){this.targetObject[this.propertyName]=e[t],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_array(e,t){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=e[t++]}_setValue_array_setNeedsUpdate(e,t){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=e[t++];this.targetObject.needsUpdate=!0}_setValue_array_setMatrixWorldNeedsUpdate(e,t){let n=this.resolvedProperty;for(let r=0,s=n.length;r!==s;++r)n[r]=e[t++];this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_arrayElement(e,t){this.resolvedProperty[this.propertyIndex]=e[t]}_setValue_arrayElement_setNeedsUpdate(e,t){this.resolvedProperty[this.propertyIndex]=e[t],this.targetObject.needsUpdate=!0}_setValue_arrayElement_setMatrixWorldNeedsUpdate(e,t){this.resolvedProperty[this.propertyIndex]=e[t],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_fromArray(e,t){this.resolvedProperty.fromArray(e,t)}_setValue_fromArray_setNeedsUpdate(e,t){this.resolvedProperty.fromArray(e,t),this.targetObject.needsUpdate=!0}_setValue_fromArray_setMatrixWorldNeedsUpdate(e,t){this.resolvedProperty.fromArray(e,t),this.targetObject.matrixWorldNeedsUpdate=!0}_getValue_unbound(e,t){this.bind(),this.getValue(e,t)}_setValue_unbound(e,t){this.bind(),this.setValue(e,t)}bind(){let e=this.node,t=this.parsedPath,n=t.objectName,r=t.propertyName,s=t.propertyIndex;if(e||(e=i.findNode(this.rootNode,t.nodeName),this.node=e),this.getValue=this._getValue_unavailable,this.setValue=this._setValue_unavailable,!e){console.warn("THREE.PropertyBinding: No target node found for track: "+this.path+".");return}if(n){let h=t.objectIndex;switch(n){case"materials":if(!e.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!e.material.materials){console.error("THREE.PropertyBinding: Can not bind to material.materials as node.material does not have a materials array.",this);return}e=e.material.materials;break;case"bones":if(!e.skeleton){console.error("THREE.PropertyBinding: Can not bind to bones as node does not have a skeleton.",this);return}e=e.skeleton.bones;for(let p=0;p<e.length;p++)if(e[p].name===h){h=p;break}break;case"map":if("map"in e){e=e.map;break}if(!e.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!e.material.map){console.error("THREE.PropertyBinding: Can not bind to material.map as node.material does not have a map.",this);return}e=e.material.map;break;default:if(e[n]===void 0){console.error("THREE.PropertyBinding: Can not bind to objectName of node undefined.",this);return}e=e[n]}if(h!==void 0){if(e[h]===void 0){console.error("THREE.PropertyBinding: Trying to bind to objectIndex of objectName, but is undefined.",this,e);return}e=e[h]}}let c=e[r];if(c===void 0){let h=t.nodeName;console.error("THREE.PropertyBinding: Trying to update property for track: "+h+"."+r+" but it wasn't found.",e);return}let l=this.Versioning.None;this.targetObject=e,e.isMaterial===!0?l=this.Versioning.NeedsUpdate:e.isObject3D===!0&&(l=this.Versioning.MatrixWorldNeedsUpdate);let u=this.BindingType.Direct;if(s!==void 0){if(r==="morphTargetInfluences"){if(!e.geometry){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.",this);return}if(!e.geometry.morphAttributes){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.morphAttributes.",this);return}e.morphTargetDictionary[s]!==void 0&&(s=e.morphTargetDictionary[s])}u=this.BindingType.ArrayElement,this.resolvedProperty=c,this.propertyIndex=s}else c.fromArray!==void 0&&c.toArray!==void 0?(u=this.BindingType.HasFromToArray,this.resolvedProperty=c):Array.isArray(c)?(u=this.BindingType.EntireArray,this.resolvedProperty=c):this.propertyName=r;this.getValue=this.GetterByBindingType[u],this.setValue=this.SetterByBindingTypeAndVersioning[u][l]}unbind(){this.node=null,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}};Ot.Composite=yu;Ot.prototype.BindingType={Direct:0,EntireArray:1,ArrayElement:2,HasFromToArray:3};Ot.prototype.Versioning={None:0,NeedsUpdate:1,MatrixWorldNeedsUpdate:2};Ot.prototype.GetterByBindingType=[Ot.prototype._getValue_direct,Ot.prototype._getValue_array,Ot.prototype._getValue_arrayElement,Ot.prototype._getValue_toArray];Ot.prototype.SetterByBindingTypeAndVersioning=[[Ot.prototype._setValue_direct,Ot.prototype._setValue_direct_setNeedsUpdate,Ot.prototype._setValue_direct_setMatrixWorldNeedsUpdate],[Ot.prototype._setValue_array,Ot.prototype._setValue_array_setNeedsUpdate,Ot.prototype._setValue_array_setMatrixWorldNeedsUpdate],[Ot.prototype._setValue_arrayElement,Ot.prototype._setValue_arrayElement_setNeedsUpdate,Ot.prototype._setValue_arrayElement_setMatrixWorldNeedsUpdate],[Ot.prototype._setValue_fromArray,Ot.prototype._setValue_fromArray_setNeedsUpdate,Ot.prototype._setValue_fromArray_setMatrixWorldNeedsUpdate]];var AE=new Float32Array(1);function Bu(i,e,t,n){let r=Ox(n);switch(t){case Pu:return i*e;case Qc:return i*e/r.components*r.byteLength;case el:return i*e/r.components*r.byteLength;case Du:return i*e*2/r.components*r.byteLength;case tl:return i*e*2/r.components*r.byteLength;case Iu:return i*e*3/r.components*r.byteLength;case Rn:return i*e*4/r.components*r.byteLength;case nl:return i*e*4/r.components*r.byteLength;case ra:case sa:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*8;case oa:case aa:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case rl:case ol:return Math.max(i,16)*Math.max(e,8)/4;case il:case sl:return Math.max(i,8)*Math.max(e,8)/2;case al:case cl:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*8;case ll:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case hl:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case ul:return Math.floor((i+4)/5)*Math.floor((e+3)/4)*16;case fl:return Math.floor((i+4)/5)*Math.floor((e+4)/5)*16;case dl:return Math.floor((i+5)/6)*Math.floor((e+4)/5)*16;case pl:return Math.floor((i+5)/6)*Math.floor((e+5)/6)*16;case ml:return Math.floor((i+7)/8)*Math.floor((e+4)/5)*16;case gl:return Math.floor((i+7)/8)*Math.floor((e+5)/6)*16;case _l:return Math.floor((i+7)/8)*Math.floor((e+7)/8)*16;case vl:return Math.floor((i+9)/10)*Math.floor((e+4)/5)*16;case yl:return Math.floor((i+9)/10)*Math.floor((e+5)/6)*16;case xl:return Math.floor((i+9)/10)*Math.floor((e+7)/8)*16;case Sl:return Math.floor((i+9)/10)*Math.floor((e+9)/10)*16;case bl:return Math.floor((i+11)/12)*Math.floor((e+9)/10)*16;case Ml:return Math.floor((i+11)/12)*Math.floor((e+11)/12)*16;case wl:case El:case Tl:return Math.ceil(i/4)*Math.ceil(e/4)*16;case Al:case Cl:return Math.ceil(i/4)*Math.ceil(e/4)*8;case Rl:case Pl:return Math.ceil(i/4)*Math.ceil(e/4)*16}throw new Error(`Unable to determine texture byte length for ${t} format.`)}function Ox(i){switch(i){case pi:case Tu:return{byteLength:1,components:1};case Ws:case Au:case Xs:return{byteLength:2,components:1};case jc:case Kc:return{byteLength:2,components:4};case Tr:case Jc:case mi:return{byteLength:4,components:1};case Cu:case Ru:return{byteLength:4,components:3}}throw new Error(`Unknown texture type ${i}.`)}typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("register",{detail:{revision:"180"}}));typeof window<"u"&&(window.__THREE__?console.warn("WARNING: Multiple instances of Three.js being imported."):window.__THREE__="180");function Fm(){let i=null,e=!1,t=null,n=null;function r(s,c){t(s,c),n=i.requestAnimationFrame(r)}return{start:function(){e!==!0&&t!==null&&(n=i.requestAnimationFrame(r),e=!0)},stop:function(){i.cancelAnimationFrame(n),e=!1},setAnimationLoop:function(s){t=s},setContext:function(s){i=s}}}function Bx(i){let e=new WeakMap;function t(l,u){let h=l.array,p=l.usage,f=h.byteLength,m=i.createBuffer();i.bindBuffer(u,m),i.bufferData(u,h,p),l.onUploadCallback();let g;if(h instanceof Float32Array)g=i.FLOAT;else if(typeof Float16Array<"u"&&h instanceof Float16Array)g=i.HALF_FLOAT;else if(h instanceof Uint16Array)l.isFloat16BufferAttribute?g=i.HALF_FLOAT:g=i.UNSIGNED_SHORT;else if(h instanceof Int16Array)g=i.SHORT;else if(h instanceof Uint32Array)g=i.UNSIGNED_INT;else if(h instanceof Int32Array)g=i.INT;else if(h instanceof Int8Array)g=i.BYTE;else if(h instanceof Uint8Array)g=i.UNSIGNED_BYTE;else if(h instanceof Uint8ClampedArray)g=i.UNSIGNED_BYTE;else throw new Error("THREE.WebGLAttributes: Unsupported buffer data format: "+h);return{buffer:m,type:g,bytesPerElement:h.BYTES_PER_ELEMENT,version:l.version,size:f}}function n(l,u,h){let p=u.array,f=u.updateRanges;if(i.bindBuffer(h,l),f.length===0)i.bufferSubData(h,0,p);else{f.sort((g,x)=>g.start-x.start);let m=0;for(let g=1;g<f.length;g++){let x=f[m],b=f[g];b.start<=x.start+x.count+1?x.count=Math.max(x.count,b.start+b.count-x.start):(++m,f[m]=b)}f.length=m+1;for(let g=0,x=f.length;g<x;g++){let b=f[g];i.bufferSubData(h,b.start*p.BYTES_PER_ELEMENT,p,b.start,b.count)}u.clearUpdateRanges()}u.onUploadCallback()}function r(l){return l.isInterleavedBufferAttribute&&(l=l.data),e.get(l)}function s(l){l.isInterleavedBufferAttribute&&(l=l.data);let u=e.get(l);u&&(i.deleteBuffer(u.buffer),e.delete(l))}function c(l,u){if(l.isInterleavedBufferAttribute&&(l=l.data),l.isGLBufferAttribute){let p=e.get(l);(!p||p.version<l.version)&&e.set(l,{buffer:l.buffer,type:l.type,bytesPerElement:l.elementSize,version:l.version});return}let h=e.get(l);if(h===void 0)e.set(l,t(l,u));else if(h.version<l.version){if(h.size!==l.array.byteLength)throw new Error("THREE.WebGLAttributes: The size of the buffer attribute's array buffer does not match the original size. Resizing buffer attributes is not supported.");n(h.buffer,l,u),h.version=l.version}}return{get:r,remove:s,update:c}}var zx=`#ifdef USE_ALPHAHASH
	if ( diffuseColor.a < getAlphaHashThreshold( vPosition ) ) discard;
#endif`,Vx=`#ifdef USE_ALPHAHASH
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
#endif`,Hx=`#ifdef USE_ALPHAMAP
	diffuseColor.a *= texture2D( alphaMap, vAlphaMapUv ).g;
#endif`,Gx=`#ifdef USE_ALPHAMAP
	uniform sampler2D alphaMap;
#endif`,Wx=`#ifdef USE_ALPHATEST
	#ifdef ALPHA_TO_COVERAGE
	diffuseColor.a = smoothstep( alphaTest, alphaTest + fwidth( diffuseColor.a ), diffuseColor.a );
	if ( diffuseColor.a == 0.0 ) discard;
	#else
	if ( diffuseColor.a < alphaTest ) discard;
	#endif
#endif`,Xx=`#ifdef USE_ALPHATEST
	uniform float alphaTest;
#endif`,qx=`#ifdef USE_AOMAP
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
#endif`,$x=`#ifdef USE_AOMAP
	uniform sampler2D aoMap;
	uniform float aoMapIntensity;
#endif`,Yx=`#ifdef USE_BATCHING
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
#endif`,Zx=`#ifdef USE_BATCHING
	mat4 batchingMatrix = getBatchingMatrix( getIndirectIndex( gl_DrawID ) );
#endif`,Jx=`vec3 transformed = vec3( position );
#ifdef USE_ALPHAHASH
	vPosition = vec3( position );
#endif`,jx=`vec3 objectNormal = vec3( normal );
#ifdef USE_TANGENT
	vec3 objectTangent = vec3( tangent.xyz );
#endif`,Kx=`float G_BlinnPhong_Implicit( ) {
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
} // validated`,Qx=`#ifdef USE_IRIDESCENCE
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
#endif`,e1=`#ifdef USE_BUMPMAP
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
#endif`,t1=`#if NUM_CLIPPING_PLANES > 0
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
#endif`,n1=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
	uniform vec4 clippingPlanes[ NUM_CLIPPING_PLANES ];
#endif`,i1=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
#endif`,r1=`#if NUM_CLIPPING_PLANES > 0
	vClipPosition = - mvPosition.xyz;
#endif`,s1=`#if defined( USE_COLOR_ALPHA )
	diffuseColor *= vColor;
#elif defined( USE_COLOR )
	diffuseColor.rgb *= vColor;
#endif`,o1=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR )
	varying vec3 vColor;
#endif`,a1=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR ) || defined( USE_INSTANCING_COLOR ) || defined( USE_BATCHING_COLOR )
	varying vec3 vColor;
#endif`,c1=`#if defined( USE_COLOR_ALPHA )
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
#endif`,l1=`#define PI 3.141592653589793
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
} // validated`,h1=`#ifdef ENVMAP_TYPE_CUBE_UV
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
#endif`,u1=`vec3 transformedNormal = objectNormal;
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
#endif`,f1=`#ifdef USE_DISPLACEMENTMAP
	uniform sampler2D displacementMap;
	uniform float displacementScale;
	uniform float displacementBias;
#endif`,d1=`#ifdef USE_DISPLACEMENTMAP
	transformed += normalize( objectNormal ) * ( texture2D( displacementMap, vDisplacementMapUv ).x * displacementScale + displacementBias );
#endif`,p1=`#ifdef USE_EMISSIVEMAP
	vec4 emissiveColor = texture2D( emissiveMap, vEmissiveMapUv );
	#ifdef DECODE_VIDEO_TEXTURE_EMISSIVE
		emissiveColor = sRGBTransferEOTF( emissiveColor );
	#endif
	totalEmissiveRadiance *= emissiveColor.rgb;
#endif`,m1=`#ifdef USE_EMISSIVEMAP
	uniform sampler2D emissiveMap;
#endif`,g1="gl_FragColor = linearToOutputTexel( gl_FragColor );",_1=`vec4 LinearTransferOETF( in vec4 value ) {
	return value;
}
vec4 sRGBTransferEOTF( in vec4 value ) {
	return vec4( mix( pow( value.rgb * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), value.rgb * 0.0773993808, vec3( lessThanEqual( value.rgb, vec3( 0.04045 ) ) ) ), value.a );
}
vec4 sRGBTransferOETF( in vec4 value ) {
	return vec4( mix( pow( value.rgb, vec3( 0.41666 ) ) * 1.055 - vec3( 0.055 ), value.rgb * 12.92, vec3( lessThanEqual( value.rgb, vec3( 0.0031308 ) ) ) ), value.a );
}`,v1=`#ifdef USE_ENVMAP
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
#endif`,y1=`#ifdef USE_ENVMAP
	uniform float envMapIntensity;
	uniform float flipEnvMap;
	uniform mat3 envMapRotation;
	#ifdef ENVMAP_TYPE_CUBE
		uniform samplerCube envMap;
	#else
		uniform sampler2D envMap;
	#endif
	
#endif`,x1=`#ifdef USE_ENVMAP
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
#endif`,S1=`#ifdef USE_ENVMAP
	#if defined( USE_BUMPMAP ) || defined( USE_NORMALMAP ) || defined( PHONG ) || defined( LAMBERT )
		#define ENV_WORLDPOS
	#endif
	#ifdef ENV_WORLDPOS
		
		varying vec3 vWorldPosition;
	#else
		varying vec3 vReflect;
		uniform float refractionRatio;
	#endif
#endif`,b1=`#ifdef USE_ENVMAP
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
#endif`,M1=`#ifdef USE_FOG
	vFogDepth = - mvPosition.z;
#endif`,w1=`#ifdef USE_FOG
	varying float vFogDepth;
#endif`,E1=`#ifdef USE_FOG
	#ifdef FOG_EXP2
		float fogFactor = 1.0 - exp( - fogDensity * fogDensity * vFogDepth * vFogDepth );
	#else
		float fogFactor = smoothstep( fogNear, fogFar, vFogDepth );
	#endif
	gl_FragColor.rgb = mix( gl_FragColor.rgb, fogColor, fogFactor );
#endif`,T1=`#ifdef USE_FOG
	uniform vec3 fogColor;
	varying float vFogDepth;
	#ifdef FOG_EXP2
		uniform float fogDensity;
	#else
		uniform float fogNear;
		uniform float fogFar;
	#endif
#endif`,A1=`#ifdef USE_GRADIENTMAP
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
}`,C1=`#ifdef USE_LIGHTMAP
	uniform sampler2D lightMap;
	uniform float lightMapIntensity;
#endif`,R1=`LambertMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularStrength = specularStrength;`,P1=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Lambert`,I1=`uniform bool receiveShadow;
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
#endif`,D1=`#ifdef USE_ENVMAP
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
#endif`,F1=`ToonMaterial material;
material.diffuseColor = diffuseColor.rgb;`,L1=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Toon`,U1=`BlinnPhongMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularColor = specular;
material.specularShininess = shininess;
material.specularStrength = specularStrength;`,N1=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_BlinnPhong`,O1=`PhysicalMaterial material;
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
#endif`,k1=`struct PhysicalMaterial {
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
}`,B1=`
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
#endif`,z1=`#if defined( RE_IndirectDiffuse )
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
#endif`,V1=`#if defined( RE_IndirectDiffuse )
	RE_IndirectDiffuse( irradiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif
#if defined( RE_IndirectSpecular )
	RE_IndirectSpecular( radiance, iblIrradiance, clearcoatRadiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif`,H1=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	gl_FragDepth = vIsPerspective == 0.0 ? gl_FragCoord.z : log2( vFragDepth ) * logDepthBufFC * 0.5;
#endif`,G1=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	uniform float logDepthBufFC;
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,W1=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,X1=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	vFragDepth = 1.0 + gl_Position.w;
	vIsPerspective = float( isPerspectiveMatrix( projectionMatrix ) );
#endif`,q1=`#ifdef USE_MAP
	vec4 sampledDiffuseColor = texture2D( map, vMapUv );
	#ifdef DECODE_VIDEO_TEXTURE
		sampledDiffuseColor = sRGBTransferEOTF( sampledDiffuseColor );
	#endif
	diffuseColor *= sampledDiffuseColor;
#endif`,$1=`#ifdef USE_MAP
	uniform sampler2D map;
#endif`,Y1=`#if defined( USE_MAP ) || defined( USE_ALPHAMAP )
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
#endif`,Z1=`#if defined( USE_POINTS_UV )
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
#endif`,J1=`float metalnessFactor = metalness;
#ifdef USE_METALNESSMAP
	vec4 texelMetalness = texture2D( metalnessMap, vMetalnessMapUv );
	metalnessFactor *= texelMetalness.b;
#endif`,j1=`#ifdef USE_METALNESSMAP
	uniform sampler2D metalnessMap;
#endif`,K1=`#ifdef USE_INSTANCING_MORPH
	float morphTargetInfluences[ MORPHTARGETS_COUNT ];
	float morphTargetBaseInfluence = texelFetch( morphTexture, ivec2( 0, gl_InstanceID ), 0 ).r;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		morphTargetInfluences[i] =  texelFetch( morphTexture, ivec2( i + 1, gl_InstanceID ), 0 ).r;
	}
#endif`,Q1=`#if defined( USE_MORPHCOLORS )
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
#endif`,tS=`#ifdef USE_MORPHTARGETS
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
#endif`,nS=`#ifdef USE_MORPHTARGETS
	transformed *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) transformed += getMorph( gl_VertexID, i, 0 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,iS=`float faceDirection = gl_FrontFacing ? 1.0 : - 1.0;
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
vec3 nonPerturbedNormal = normal;`,rS=`#ifdef USE_NORMALMAP_OBJECTSPACE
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
#endif`,sS=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,oS=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,aS=`#ifndef FLAT_SHADED
	vNormal = normalize( transformedNormal );
	#ifdef USE_TANGENT
		vTangent = normalize( transformedTangent );
		vBitangent = normalize( cross( vNormal, vTangent ) * tangent.w );
	#endif
#endif`,cS=`#ifdef USE_NORMALMAP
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
#endif`,lS=`#ifdef USE_CLEARCOAT
	vec3 clearcoatNormal = nonPerturbedNormal;
#endif`,hS=`#ifdef USE_CLEARCOAT_NORMALMAP
	vec3 clearcoatMapN = texture2D( clearcoatNormalMap, vClearcoatNormalMapUv ).xyz * 2.0 - 1.0;
	clearcoatMapN.xy *= clearcoatNormalScale;
	clearcoatNormal = normalize( tbn2 * clearcoatMapN );
#endif`,uS=`#ifdef USE_CLEARCOATMAP
	uniform sampler2D clearcoatMap;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	uniform sampler2D clearcoatNormalMap;
	uniform vec2 clearcoatNormalScale;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	uniform sampler2D clearcoatRoughnessMap;
#endif`,fS=`#ifdef USE_IRIDESCENCEMAP
	uniform sampler2D iridescenceMap;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	uniform sampler2D iridescenceThicknessMap;
#endif`,dS=`#ifdef OPAQUE
diffuseColor.a = 1.0;
#endif
#ifdef USE_TRANSMISSION
diffuseColor.a *= material.transmissionAlpha;
#endif
gl_FragColor = vec4( outgoingLight, diffuseColor.a );`,pS=`vec3 packNormalToRGB( const in vec3 normal ) {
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
}`,mS=`#ifdef PREMULTIPLIED_ALPHA
	gl_FragColor.rgb *= gl_FragColor.a;
#endif`,gS=`vec4 mvPosition = vec4( transformed, 1.0 );
#ifdef USE_BATCHING
	mvPosition = batchingMatrix * mvPosition;
#endif
#ifdef USE_INSTANCING
	mvPosition = instanceMatrix * mvPosition;
#endif
mvPosition = modelViewMatrix * mvPosition;
gl_Position = projectionMatrix * mvPosition;`,_S=`#ifdef DITHERING
	gl_FragColor.rgb = dithering( gl_FragColor.rgb );
#endif`,vS=`#ifdef DITHERING
	vec3 dithering( vec3 color ) {
		float grid_position = rand( gl_FragCoord.xy );
		vec3 dither_shift_RGB = vec3( 0.25 / 255.0, -0.25 / 255.0, 0.25 / 255.0 );
		dither_shift_RGB = mix( 2.0 * dither_shift_RGB, -2.0 * dither_shift_RGB, grid_position );
		return color + dither_shift_RGB;
	}
#endif`,yS=`float roughnessFactor = roughness;
#ifdef USE_ROUGHNESSMAP
	vec4 texelRoughness = texture2D( roughnessMap, vRoughnessMapUv );
	roughnessFactor *= texelRoughness.g;
#endif`,xS=`#ifdef USE_ROUGHNESSMAP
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
#endif`,bS=`#if NUM_SPOT_LIGHT_COORDS > 0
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
#endif`,MS=`#if ( defined( USE_SHADOWMAP ) && ( NUM_DIR_LIGHT_SHADOWS > 0 || NUM_POINT_LIGHT_SHADOWS > 0 ) ) || ( NUM_SPOT_LIGHT_COORDS > 0 )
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
#endif`,wS=`float getShadowMask() {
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
}`,ES=`#ifdef USE_SKINNING
	mat4 boneMatX = getBoneMatrix( skinIndex.x );
	mat4 boneMatY = getBoneMatrix( skinIndex.y );
	mat4 boneMatZ = getBoneMatrix( skinIndex.z );
	mat4 boneMatW = getBoneMatrix( skinIndex.w );
#endif`,TS=`#ifdef USE_SKINNING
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
#endif`,AS=`#ifdef USE_SKINNING
	vec4 skinVertex = bindMatrix * vec4( transformed, 1.0 );
	vec4 skinned = vec4( 0.0 );
	skinned += boneMatX * skinVertex * skinWeight.x;
	skinned += boneMatY * skinVertex * skinWeight.y;
	skinned += boneMatZ * skinVertex * skinWeight.z;
	skinned += boneMatW * skinVertex * skinWeight.w;
	transformed = ( bindMatrixInverse * skinned ).xyz;
#endif`,CS=`#ifdef USE_SKINNING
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
#endif`,RS=`float specularStrength;
#ifdef USE_SPECULARMAP
	vec4 texelSpecular = texture2D( specularMap, vSpecularMapUv );
	specularStrength = texelSpecular.r;
#else
	specularStrength = 1.0;
#endif`,PS=`#ifdef USE_SPECULARMAP
	uniform sampler2D specularMap;
#endif`,IS=`#if defined( TONE_MAPPING )
	gl_FragColor.rgb = toneMapping( gl_FragColor.rgb );
#endif`,DS=`#ifndef saturate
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
vec3 CustomToneMapping( vec3 color ) { return color; }`,FS=`#ifdef USE_TRANSMISSION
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
#endif`,LS=`#ifdef USE_TRANSMISSION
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
#endif`,US=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,NS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,OS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,kS=`#if defined( USE_ENVMAP ) || defined( DISTANCE ) || defined ( USE_SHADOWMAP ) || defined ( USE_TRANSMISSION ) || NUM_SPOT_LIGHT_COORDS > 0
	vec4 worldPosition = vec4( transformed, 1.0 );
	#ifdef USE_BATCHING
		worldPosition = batchingMatrix * worldPosition;
	#endif
	#ifdef USE_INSTANCING
		worldPosition = instanceMatrix * worldPosition;
	#endif
	worldPosition = modelMatrix * worldPosition;
#endif`,BS=`varying vec2 vUv;
uniform mat3 uvTransform;
void main() {
	vUv = ( uvTransform * vec3( uv, 1 ) ).xy;
	gl_Position = vec4( position.xy, 1.0, 1.0 );
}`,zS=`uniform sampler2D t2D;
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
}`,VS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,HS=`#ifdef ENVMAP_TYPE_CUBE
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
}`,GS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,WS=`uniform samplerCube tCube;
uniform float tFlip;
uniform float opacity;
varying vec3 vWorldDirection;
void main() {
	vec4 texColor = textureCube( tCube, vec3( tFlip * vWorldDirection.x, vWorldDirection.yz ) );
	gl_FragColor = texColor;
	gl_FragColor.a *= opacity;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,XS=`#include <common>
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
}`,qS=`#if DEPTH_PACKING == 3200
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
}`,$S=`#define DISTANCE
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
}`,YS=`#define DISTANCE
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
}`,jS=`uniform float scale;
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
}`,KS=`uniform vec3 diffuse;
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
}`,QS=`#include <common>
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
}`,eb=`uniform vec3 diffuse;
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
}`,tb=`#define LAMBERT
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
}`,nb=`#define LAMBERT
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
}`,ib=`#define MATCAP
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
}`,rb=`#define MATCAP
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
}`,sb=`#define NORMAL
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
}`,ob=`#define NORMAL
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
}`,ab=`#define PHONG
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
}`,cb=`#define PHONG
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
}`,lb=`#define STANDARD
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
}`,hb=`#define STANDARD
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
}`,ub=`#define TOON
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
}`,fb=`#define TOON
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
}`,db=`uniform float size;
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
}`,pb=`uniform vec3 diffuse;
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
}`,mb=`#include <common>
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
}`,gb=`uniform vec3 color;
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
}`,_b=`uniform float rotation;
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
}`,vb=`uniform vec3 diffuse;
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
}`,pt={alphahash_fragment:zx,alphahash_pars_fragment:Vx,alphamap_fragment:Hx,alphamap_pars_fragment:Gx,alphatest_fragment:Wx,alphatest_pars_fragment:Xx,aomap_fragment:qx,aomap_pars_fragment:$x,batching_pars_vertex:Yx,batching_vertex:Zx,begin_vertex:Jx,beginnormal_vertex:jx,bsdfs:Kx,iridescence_fragment:Qx,bumpmap_pars_fragment:e1,clipping_planes_fragment:t1,clipping_planes_pars_fragment:n1,clipping_planes_pars_vertex:i1,clipping_planes_vertex:r1,color_fragment:s1,color_pars_fragment:o1,color_pars_vertex:a1,color_vertex:c1,common:l1,cube_uv_reflection_fragment:h1,defaultnormal_vertex:u1,displacementmap_pars_vertex:f1,displacementmap_vertex:d1,emissivemap_fragment:p1,emissivemap_pars_fragment:m1,colorspace_fragment:g1,colorspace_pars_fragment:_1,envmap_fragment:v1,envmap_common_pars_fragment:y1,envmap_pars_fragment:x1,envmap_pars_vertex:S1,envmap_physical_pars_fragment:D1,envmap_vertex:b1,fog_vertex:M1,fog_pars_vertex:w1,fog_fragment:E1,fog_pars_fragment:T1,gradientmap_pars_fragment:A1,lightmap_pars_fragment:C1,lights_lambert_fragment:R1,lights_lambert_pars_fragment:P1,lights_pars_begin:I1,lights_toon_fragment:F1,lights_toon_pars_fragment:L1,lights_phong_fragment:U1,lights_phong_pars_fragment:N1,lights_physical_fragment:O1,lights_physical_pars_fragment:k1,lights_fragment_begin:B1,lights_fragment_maps:z1,lights_fragment_end:V1,logdepthbuf_fragment:H1,logdepthbuf_pars_fragment:G1,logdepthbuf_pars_vertex:W1,logdepthbuf_vertex:X1,map_fragment:q1,map_pars_fragment:$1,map_particle_fragment:Y1,map_particle_pars_fragment:Z1,metalnessmap_fragment:J1,metalnessmap_pars_fragment:j1,morphinstance_vertex:K1,morphcolor_vertex:Q1,morphnormal_vertex:eS,morphtarget_pars_vertex:tS,morphtarget_vertex:nS,normal_fragment_begin:iS,normal_fragment_maps:rS,normal_pars_fragment:sS,normal_pars_vertex:oS,normal_vertex:aS,normalmap_pars_fragment:cS,clearcoat_normal_fragment_begin:lS,clearcoat_normal_fragment_maps:hS,clearcoat_pars_fragment:uS,iridescence_pars_fragment:fS,opaque_fragment:dS,packing:pS,premultiplied_alpha_fragment:mS,project_vertex:gS,dithering_fragment:_S,dithering_pars_fragment:vS,roughnessmap_fragment:yS,roughnessmap_pars_fragment:xS,shadowmap_pars_fragment:SS,shadowmap_pars_vertex:bS,shadowmap_vertex:MS,shadowmask_pars_fragment:wS,skinbase_vertex:ES,skinning_pars_vertex:TS,skinning_vertex:AS,skinnormal_vertex:CS,specularmap_fragment:RS,specularmap_pars_fragment:PS,tonemapping_fragment:IS,tonemapping_pars_fragment:DS,transmission_fragment:FS,transmission_pars_fragment:LS,uv_pars_fragment:US,uv_pars_vertex:NS,uv_vertex:OS,worldpos_vertex:kS,background_vert:BS,background_frag:zS,backgroundCube_vert:VS,backgroundCube_frag:HS,cube_vert:GS,cube_frag:WS,depth_vert:XS,depth_frag:qS,distanceRGBA_vert:$S,distanceRGBA_frag:YS,equirect_vert:ZS,equirect_frag:JS,linedashed_vert:jS,linedashed_frag:KS,meshbasic_vert:QS,meshbasic_frag:eb,meshlambert_vert:tb,meshlambert_frag:nb,meshmatcap_vert:ib,meshmatcap_frag:rb,meshnormal_vert:sb,meshnormal_frag:ob,meshphong_vert:ab,meshphong_frag:cb,meshphysical_vert:lb,meshphysical_frag:hb,meshtoon_vert:ub,meshtoon_frag:fb,points_vert:db,points_frag:pb,shadow_vert:mb,shadow_frag:gb,sprite_vert:_b,sprite_frag:vb},Le={common:{diffuse:{value:new Je(16777215)},opacity:{value:1},map:{value:null},mapTransform:{value:new ft},alphaMap:{value:null},alphaMapTransform:{value:new ft},alphaTest:{value:0}},specularmap:{specularMap:{value:null},specularMapTransform:{value:new ft}},envmap:{envMap:{value:null},envMapRotation:{value:new ft},flipEnvMap:{value:-1},reflectivity:{value:1},ior:{value:1.5},refractionRatio:{value:.98}},aomap:{aoMap:{value:null},aoMapIntensity:{value:1},aoMapTransform:{value:new ft}},lightmap:{lightMap:{value:null},lightMapIntensity:{value:1},lightMapTransform:{value:new ft}},bumpmap:{bumpMap:{value:null},bumpMapTransform:{value:new ft},bumpScale:{value:1}},normalmap:{normalMap:{value:null},normalMapTransform:{value:new ft},normalScale:{value:new dt(1,1)}},displacementmap:{displacementMap:{value:null},displacementMapTransform:{value:new ft},displacementScale:{value:1},displacementBias:{value:0}},emissivemap:{emissiveMap:{value:null},emissiveMapTransform:{value:new ft}},metalnessmap:{metalnessMap:{value:null},metalnessMapTransform:{value:new ft}},roughnessmap:{roughnessMap:{value:null},roughnessMapTransform:{value:new ft}},gradientmap:{gradientMap:{value:null}},fog:{fogDensity:{value:25e-5},fogNear:{value:1},fogFar:{value:2e3},fogColor:{value:new Je(16777215)}},lights:{ambientLightColor:{value:[]},lightProbe:{value:[]},directionalLights:{value:[],properties:{direction:{},color:{}}},directionalLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},directionalShadowMap:{value:[]},directionalShadowMatrix:{value:[]},spotLights:{value:[],properties:{color:{},position:{},direction:{},distance:{},coneCos:{},penumbraCos:{},decay:{}}},spotLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},spotLightMap:{value:[]},spotShadowMap:{value:[]},spotLightMatrix:{value:[]},pointLights:{value:[],properties:{color:{},position:{},decay:{},distance:{}}},pointLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{},shadowCameraNear:{},shadowCameraFar:{}}},pointShadowMap:{value:[]},pointShadowMatrix:{value:[]},hemisphereLights:{value:[],properties:{direction:{},skyColor:{},groundColor:{}}},rectAreaLights:{value:[],properties:{color:{},position:{},width:{},height:{}}},ltc_1:{value:null},ltc_2:{value:null}},points:{diffuse:{value:new Je(16777215)},opacity:{value:1},size:{value:1},scale:{value:1},map:{value:null},alphaMap:{value:null},alphaMapTransform:{value:new ft},alphaTest:{value:0},uvTransform:{value:new ft}},sprite:{diffuse:{value:new Je(16777215)},opacity:{value:1},center:{value:new dt(.5,.5)},rotation:{value:0},map:{value:null},mapTransform:{value:new ft},alphaMap:{value:null},alphaMapTransform:{value:new ft},alphaTest:{value:0}}},Bi={basic:{uniforms:_n([Le.common,Le.specularmap,Le.envmap,Le.aomap,Le.lightmap,Le.fog]),vertexShader:pt.meshbasic_vert,fragmentShader:pt.meshbasic_frag},lambert:{uniforms:_n([Le.common,Le.specularmap,Le.envmap,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.fog,Le.lights,{emissive:{value:new Je(0)}}]),vertexShader:pt.meshlambert_vert,fragmentShader:pt.meshlambert_frag},phong:{uniforms:_n([Le.common,Le.specularmap,Le.envmap,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.fog,Le.lights,{emissive:{value:new Je(0)},specular:{value:new Je(1118481)},shininess:{value:30}}]),vertexShader:pt.meshphong_vert,fragmentShader:pt.meshphong_frag},standard:{uniforms:_n([Le.common,Le.envmap,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.roughnessmap,Le.metalnessmap,Le.fog,Le.lights,{emissive:{value:new Je(0)},roughness:{value:1},metalness:{value:0},envMapIntensity:{value:1}}]),vertexShader:pt.meshphysical_vert,fragmentShader:pt.meshphysical_frag},toon:{uniforms:_n([Le.common,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.gradientmap,Le.fog,Le.lights,{emissive:{value:new Je(0)}}]),vertexShader:pt.meshtoon_vert,fragmentShader:pt.meshtoon_frag},matcap:{uniforms:_n([Le.common,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.fog,{matcap:{value:null}}]),vertexShader:pt.meshmatcap_vert,fragmentShader:pt.meshmatcap_frag},points:{uniforms:_n([Le.points,Le.fog]),vertexShader:pt.points_vert,fragmentShader:pt.points_frag},dashed:{uniforms:_n([Le.common,Le.fog,{scale:{value:1},dashSize:{value:1},totalSize:{value:2}}]),vertexShader:pt.linedashed_vert,fragmentShader:pt.linedashed_frag},depth:{uniforms:_n([Le.common,Le.displacementmap]),vertexShader:pt.depth_vert,fragmentShader:pt.depth_frag},normal:{uniforms:_n([Le.common,Le.bumpmap,Le.normalmap,Le.displacementmap,{opacity:{value:1}}]),vertexShader:pt.meshnormal_vert,fragmentShader:pt.meshnormal_frag},sprite:{uniforms:_n([Le.sprite,Le.fog]),vertexShader:pt.sprite_vert,fragmentShader:pt.sprite_frag},background:{uniforms:{uvTransform:{value:new ft},t2D:{value:null},backgroundIntensity:{value:1}},vertexShader:pt.background_vert,fragmentShader:pt.background_frag},backgroundCube:{uniforms:{envMap:{value:null},flipEnvMap:{value:-1},backgroundBlurriness:{value:0},backgroundIntensity:{value:1},backgroundRotation:{value:new ft}},vertexShader:pt.backgroundCube_vert,fragmentShader:pt.backgroundCube_frag},cube:{uniforms:{tCube:{value:null},tFlip:{value:-1},opacity:{value:1}},vertexShader:pt.cube_vert,fragmentShader:pt.cube_frag},equirect:{uniforms:{tEquirect:{value:null}},vertexShader:pt.equirect_vert,fragmentShader:pt.equirect_frag},distanceRGBA:{uniforms:_n([Le.common,Le.displacementmap,{referencePosition:{value:new K},nearDistance:{value:1},farDistance:{value:1e3}}]),vertexShader:pt.distanceRGBA_vert,fragmentShader:pt.distanceRGBA_frag},shadow:{uniforms:_n([Le.lights,Le.fog,{color:{value:new Je(0)},opacity:{value:1}}]),vertexShader:pt.shadow_vert,fragmentShader:pt.shadow_frag}};Bi.physical={uniforms:_n([Bi.standard.uniforms,{clearcoat:{value:0},clearcoatMap:{value:null},clearcoatMapTransform:{value:new ft},clearcoatNormalMap:{value:null},clearcoatNormalMapTransform:{value:new ft},clearcoatNormalScale:{value:new dt(1,1)},clearcoatRoughness:{value:0},clearcoatRoughnessMap:{value:null},clearcoatRoughnessMapTransform:{value:new ft},dispersion:{value:0},iridescence:{value:0},iridescenceMap:{value:null},iridescenceMapTransform:{value:new ft},iridescenceIOR:{value:1.3},iridescenceThicknessMinimum:{value:100},iridescenceThicknessMaximum:{value:400},iridescenceThicknessMap:{value:null},iridescenceThicknessMapTransform:{value:new ft},sheen:{value:0},sheenColor:{value:new Je(0)},sheenColorMap:{value:null},sheenColorMapTransform:{value:new ft},sheenRoughness:{value:1},sheenRoughnessMap:{value:null},sheenRoughnessMapTransform:{value:new ft},transmission:{value:0},transmissionMap:{value:null},transmissionMapTransform:{value:new ft},transmissionSamplerSize:{value:new dt},transmissionSamplerMap:{value:null},thickness:{value:0},thicknessMap:{value:null},thicknessMapTransform:{value:new ft},attenuationDistance:{value:0},attenuationColor:{value:new Je(0)},specularColor:{value:new Je(1,1,1)},specularColorMap:{value:null},specularColorMapTransform:{value:new ft},specularIntensity:{value:1},specularIntensityMap:{value:null},specularIntensityMapTransform:{value:new ft},anisotropyVector:{value:new dt},anisotropyMap:{value:null},anisotropyMapTransform:{value:new ft}}]),vertexShader:pt.meshphysical_vert,fragmentShader:pt.meshphysical_frag};var Dl={r:0,b:0,g:0},es=new Mn,yb=new Dt;function xb(i,e,t,n,r,s,c){let l=new Je(0),u=s===!0?0:1,h,p,f=null,m=0,g=null;function x(w){let M=w.isScene===!0?w.background:null;return M&&M.isTexture&&(M=(w.backgroundBlurriness>0?t:e).get(M)),M}function b(w){let M=!1,R=x(w);R===null?v(l,u):R&&R.isColor&&(v(R,1),M=!0);let C=i.xr.getEnvironmentBlendMode();C==="additive"?n.buffers.color.setClear(0,0,0,1,c):C==="alpha-blend"&&n.buffers.color.setClear(0,0,0,0,c),(i.autoClear||M)&&(n.buffers.depth.setTest(!0),n.buffers.depth.setMask(!0),n.buffers.color.setMask(!0),i.clear(i.autoClearColor,i.autoClearDepth,i.autoClearStencil))}function y(w,M){let R=x(M);R&&(R.isCubeTexture||R.mapping===na)?(p===void 0&&(p=new kt(new br(1,1,1),new fi({name:"BackgroundCubeMaterial",uniforms:Qr(Bi.backgroundCube.uniforms),vertexShader:Bi.backgroundCube.vertexShader,fragmentShader:Bi.backgroundCube.fragmentShader,side:cn,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),p.geometry.deleteAttribute("normal"),p.geometry.deleteAttribute("uv"),p.onBeforeRender=function(C,O,F){this.matrixWorld.copyPosition(F.matrixWorld)},Object.defineProperty(p.material,"envMap",{get:function(){return this.uniforms.envMap.value}}),r.update(p)),es.copy(M.backgroundRotation),es.x*=-1,es.y*=-1,es.z*=-1,R.isCubeTexture&&R.isRenderTargetTexture===!1&&(es.y*=-1,es.z*=-1),p.material.uniforms.envMap.value=R,p.material.uniforms.flipEnvMap.value=R.isCubeTexture&&R.isRenderTargetTexture===!1?-1:1,p.material.uniforms.backgroundBlurriness.value=M.backgroundBlurriness,p.material.uniforms.backgroundIntensity.value=M.backgroundIntensity,p.material.uniforms.backgroundRotation.value.setFromMatrix4(yb.makeRotationFromEuler(es)),p.material.toneMapped=wt.getTransfer(R.colorSpace)!==It,(f!==R||m!==R.version||g!==i.toneMapping)&&(p.material.needsUpdate=!0,f=R,m=R.version,g=i.toneMapping),p.layers.enableAll(),w.unshift(p,p.geometry,p.material,0,0,null)):R&&R.isTexture&&(h===void 0&&(h=new kt(new Mr(2,2),new fi({name:"BackgroundMaterial",uniforms:Qr(Bi.background.uniforms),vertexShader:Bi.background.vertexShader,fragmentShader:Bi.background.fragmentShader,side:hi,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),h.geometry.deleteAttribute("normal"),Object.defineProperty(h.material,"map",{get:function(){return this.uniforms.t2D.value}}),r.update(h)),h.material.uniforms.t2D.value=R,h.material.uniforms.backgroundIntensity.value=M.backgroundIntensity,h.material.toneMapped=wt.getTransfer(R.colorSpace)!==It,R.matrixAutoUpdate===!0&&R.updateMatrix(),h.material.uniforms.uvTransform.value.copy(R.matrix),(f!==R||m!==R.version||g!==i.toneMapping)&&(h.material.needsUpdate=!0,f=R,m=R.version,g=i.toneMapping),h.layers.enableAll(),w.unshift(h,h.geometry,h.material,0,0,null))}function v(w,M){w.getRGB(Dl,Nu(i)),n.buffers.color.setClear(Dl.r,Dl.g,Dl.b,M,c)}function T(){p!==void 0&&(p.geometry.dispose(),p.material.dispose(),p=void 0),h!==void 0&&(h.geometry.dispose(),h.material.dispose(),h=void 0)}return{getClearColor:function(){return l},setClearColor:function(w,M=1){l.set(w),u=M,v(l,u)},getClearAlpha:function(){return u},setClearAlpha:function(w){u=w,v(l,u)},render:b,addToRenderList:y,dispose:T}}function Sb(i,e){let t=i.getParameter(i.MAX_VERTEX_ATTRIBS),n={},r=m(null),s=r,c=!1;function l(A,B,U,H,W){let Y=!1,q=f(H,U,B);s!==q&&(s=q,h(s.object)),Y=g(A,H,U,W),Y&&x(A,H,U,W),W!==null&&e.update(W,i.ELEMENT_ARRAY_BUFFER),(Y||c)&&(c=!1,M(A,B,U,H),W!==null&&i.bindBuffer(i.ELEMENT_ARRAY_BUFFER,e.get(W).buffer))}function u(){return i.createVertexArray()}function h(A){return i.bindVertexArray(A)}function p(A){return i.deleteVertexArray(A)}function f(A,B,U){let H=U.wireframe===!0,W=n[A.id];W===void 0&&(W={},n[A.id]=W);let Y=W[B.id];Y===void 0&&(Y={},W[B.id]=Y);let q=Y[H];return q===void 0&&(q=m(u()),Y[H]=q),q}function m(A){let B=[],U=[],H=[];for(let W=0;W<t;W++)B[W]=0,U[W]=0,H[W]=0;return{geometry:null,program:null,wireframe:!1,newAttributes:B,enabledAttributes:U,attributeDivisors:H,object:A,attributes:{},index:null}}function g(A,B,U,H){let W=s.attributes,Y=B.attributes,q=0,$=U.getAttributes();for(let G in $)if($[G].location>=0){let ie=W[G],ge=Y[G];if(ge===void 0&&(G==="instanceMatrix"&&A.instanceMatrix&&(ge=A.instanceMatrix),G==="instanceColor"&&A.instanceColor&&(ge=A.instanceColor)),ie===void 0||ie.attribute!==ge||ge&&ie.data!==ge.data)return!0;q++}return s.attributesNum!==q||s.index!==H}function x(A,B,U,H){let W={},Y=B.attributes,q=0,$=U.getAttributes();for(let G in $)if($[G].location>=0){let ie=Y[G];ie===void 0&&(G==="instanceMatrix"&&A.instanceMatrix&&(ie=A.instanceMatrix),G==="instanceColor"&&A.instanceColor&&(ie=A.instanceColor));let ge={};ge.attribute=ie,ie&&ie.data&&(ge.data=ie.data),W[G]=ge,q++}s.attributes=W,s.attributesNum=q,s.index=H}function b(){let A=s.newAttributes;for(let B=0,U=A.length;B<U;B++)A[B]=0}function y(A){v(A,0)}function v(A,B){let U=s.newAttributes,H=s.enabledAttributes,W=s.attributeDivisors;U[A]=1,H[A]===0&&(i.enableVertexAttribArray(A),H[A]=1),W[A]!==B&&(i.vertexAttribDivisor(A,B),W[A]=B)}function T(){let A=s.newAttributes,B=s.enabledAttributes;for(let U=0,H=B.length;U<H;U++)B[U]!==A[U]&&(i.disableVertexAttribArray(U),B[U]=0)}function w(A,B,U,H,W,Y,q){q===!0?i.vertexAttribIPointer(A,B,U,W,Y):i.vertexAttribPointer(A,B,U,H,W,Y)}function M(A,B,U,H){b();let W=H.attributes,Y=U.getAttributes(),q=B.defaultAttributeValues;for(let $ in Y){let G=Y[$];if(G.location>=0){let j=W[$];if(j===void 0&&($==="instanceMatrix"&&A.instanceMatrix&&(j=A.instanceMatrix),$==="instanceColor"&&A.instanceColor&&(j=A.instanceColor)),j!==void 0){let ie=j.normalized,ge=j.itemSize,De=e.get(j);if(De===void 0)continue;let $e=De.buffer,at=De.type,rt=De.bytesPerElement,le=at===i.INT||at===i.UNSIGNED_INT||j.gpuType===Jc;if(j.isInterleavedBufferAttribute){let ce=j.data,be=ce.stride,We=j.offset;if(ce.isInstancedInterleavedBuffer){for(let Ce=0;Ce<G.locationSize;Ce++)v(G.location+Ce,ce.meshPerAttribute);A.isInstancedMesh!==!0&&H._maxInstanceCount===void 0&&(H._maxInstanceCount=ce.meshPerAttribute*ce.count)}else for(let Ce=0;Ce<G.locationSize;Ce++)y(G.location+Ce);i.bindBuffer(i.ARRAY_BUFFER,$e);for(let Ce=0;Ce<G.locationSize;Ce++)w(G.location+Ce,ge/G.locationSize,at,ie,be*rt,(We+ge/G.locationSize*Ce)*rt,le)}else{if(j.isInstancedBufferAttribute){for(let ce=0;ce<G.locationSize;ce++)v(G.location+ce,j.meshPerAttribute);A.isInstancedMesh!==!0&&H._maxInstanceCount===void 0&&(H._maxInstanceCount=j.meshPerAttribute*j.count)}else for(let ce=0;ce<G.locationSize;ce++)y(G.location+ce);i.bindBuffer(i.ARRAY_BUFFER,$e);for(let ce=0;ce<G.locationSize;ce++)w(G.location+ce,ge/G.locationSize,at,ie,ge*rt,ge/G.locationSize*ce*rt,le)}}else if(q!==void 0){let ie=q[$];if(ie!==void 0)switch(ie.length){case 2:i.vertexAttrib2fv(G.location,ie);break;case 3:i.vertexAttrib3fv(G.location,ie);break;case 4:i.vertexAttrib4fv(G.location,ie);break;default:i.vertexAttrib1fv(G.location,ie)}}}}T()}function R(){F();for(let A in n){let B=n[A];for(let U in B){let H=B[U];for(let W in H)p(H[W].object),delete H[W];delete B[U]}delete n[A]}}function C(A){if(n[A.id]===void 0)return;let B=n[A.id];for(let U in B){let H=B[U];for(let W in H)p(H[W].object),delete H[W];delete B[U]}delete n[A.id]}function O(A){for(let B in n){let U=n[B];if(U[A.id]===void 0)continue;let H=U[A.id];for(let W in H)p(H[W].object),delete H[W];delete U[A.id]}}function F(){P(),c=!0,s!==r&&(s=r,h(s.object))}function P(){r.geometry=null,r.program=null,r.wireframe=!1}return{setup:l,reset:F,resetDefaultState:P,dispose:R,releaseStatesOfGeometry:C,releaseStatesOfProgram:O,initAttributes:b,enableAttribute:y,disableUnusedAttributes:T}}function bb(i,e,t){let n;function r(h){n=h}function s(h,p){i.drawArrays(n,h,p),t.update(p,n,1)}function c(h,p,f){f!==0&&(i.drawArraysInstanced(n,h,p,f),t.update(p,n,f))}function l(h,p,f){if(f===0)return;e.get("WEBGL_multi_draw").multiDrawArraysWEBGL(n,h,0,p,0,f);let g=0;for(let x=0;x<f;x++)g+=p[x];t.update(g,n,1)}function u(h,p,f,m){if(f===0)return;let g=e.get("WEBGL_multi_draw");if(g===null)for(let x=0;x<h.length;x++)c(h[x],p[x],m[x]);else{g.multiDrawArraysInstancedWEBGL(n,h,0,p,0,m,0,f);let x=0;for(let b=0;b<f;b++)x+=p[b]*m[b];t.update(x,n,1)}}this.setMode=r,this.render=s,this.renderInstances=c,this.renderMultiDraw=l,this.renderMultiDrawInstances=u}function Mb(i,e,t,n){let r;function s(){if(r!==void 0)return r;if(e.has("EXT_texture_filter_anisotropic")===!0){let O=e.get("EXT_texture_filter_anisotropic");r=i.getParameter(O.MAX_TEXTURE_MAX_ANISOTROPY_EXT)}else r=0;return r}function c(O){return!(O!==Rn&&n.convert(O)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_FORMAT))}function l(O){let F=O===Xs&&(e.has("EXT_color_buffer_half_float")||e.has("EXT_color_buffer_float"));return!(O!==pi&&n.convert(O)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_TYPE)&&O!==mi&&!F)}function u(O){if(O==="highp"){if(i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.HIGH_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.HIGH_FLOAT).precision>0)return"highp";O="mediump"}return O==="mediump"&&i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.MEDIUM_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.MEDIUM_FLOAT).precision>0?"mediump":"lowp"}let h=t.precision!==void 0?t.precision:"highp",p=u(h);p!==h&&(console.warn("THREE.WebGLRenderer:",h,"not supported, using",p,"instead."),h=p);let f=t.logarithmicDepthBuffer===!0,m=t.reversedDepthBuffer===!0&&e.has("EXT_clip_control"),g=i.getParameter(i.MAX_TEXTURE_IMAGE_UNITS),x=i.getParameter(i.MAX_VERTEX_TEXTURE_IMAGE_UNITS),b=i.getParameter(i.MAX_TEXTURE_SIZE),y=i.getParameter(i.MAX_CUBE_MAP_TEXTURE_SIZE),v=i.getParameter(i.MAX_VERTEX_ATTRIBS),T=i.getParameter(i.MAX_VERTEX_UNIFORM_VECTORS),w=i.getParameter(i.MAX_VARYING_VECTORS),M=i.getParameter(i.MAX_FRAGMENT_UNIFORM_VECTORS),R=x>0,C=i.getParameter(i.MAX_SAMPLES);return{isWebGL2:!0,getMaxAnisotropy:s,getMaxPrecision:u,textureFormatReadable:c,textureTypeReadable:l,precision:h,logarithmicDepthBuffer:f,reversedDepthBuffer:m,maxTextures:g,maxVertexTextures:x,maxTextureSize:b,maxCubemapSize:y,maxAttributes:v,maxVertexUniforms:T,maxVaryings:w,maxFragmentUniforms:M,vertexTextures:R,maxSamples:C}}function wb(i){let e=this,t=null,n=0,r=!1,s=!1,c=new Fi,l=new ft,u={value:null,needsUpdate:!1};this.uniform=u,this.numPlanes=0,this.numIntersection=0,this.init=function(f,m){let g=f.length!==0||m||n!==0||r;return r=m,n=f.length,g},this.beginShadows=function(){s=!0,p(null)},this.endShadows=function(){s=!1},this.setGlobalState=function(f,m){t=p(f,m,0)},this.setState=function(f,m,g){let x=f.clippingPlanes,b=f.clipIntersection,y=f.clipShadows,v=i.get(f);if(!r||x===null||x.length===0||s&&!y)s?p(null):h();else{let T=s?0:n,w=T*4,M=v.clippingState||null;u.value=M,M=p(x,m,w,g);for(let R=0;R!==w;++R)M[R]=t[R];v.clippingState=M,this.numIntersection=b?this.numPlanes:0,this.numPlanes+=T}};function h(){u.value!==t&&(u.value=t,u.needsUpdate=n>0),e.numPlanes=n,e.numIntersection=0}function p(f,m,g,x){let b=f!==null?f.length:0,y=null;if(b!==0){if(y=u.value,x!==!0||y===null){let v=g+b*4,T=m.matrixWorldInverse;l.getNormalMatrix(T),(y===null||y.length<v)&&(y=new Float32Array(v));for(let w=0,M=g;w!==b;++w,M+=4)c.copy(f[w]).applyMatrix4(T,l),c.normal.toArray(y,M),y[M+3]=c.constant}u.value=y,u.needsUpdate=!0}return e.numPlanes=b,e.numIntersection=0,y}}function Eb(i){let e=new WeakMap;function t(c,l){return l===$c?c.mapping=jr:l===Yc&&(c.mapping=Kr),c}function n(c){if(c&&c.isTexture){let l=c.mapping;if(l===$c||l===Yc)if(e.has(c)){let u=e.get(c).texture;return t(u,c.mapping)}else{let u=c.image;if(u&&u.height>0){let h=new wc(u.height);return h.fromEquirectangularTexture(i,c),e.set(c,h),c.addEventListener("dispose",r),t(h.texture,c.mapping)}else return null}}return c}function r(c){let l=c.target;l.removeEventListener("dispose",r);let u=e.get(l);u!==void 0&&(e.delete(l),u.dispose())}function s(){e=new WeakMap}return{get:n,dispose:s}}var Zs=4,lm=[.125,.215,.35,.446,.526,.582],is=20,zu=new ea,hm=new Je,Vu=null,Hu=0,Gu=0,Wu=!1,ns=(1+Math.sqrt(5))/2,Ys=1/ns,um=[new K(-ns,Ys,0),new K(ns,Ys,0),new K(-Ys,0,ns),new K(Ys,0,ns),new K(0,ns,-Ys),new K(0,ns,Ys),new K(-1,1,-1),new K(1,1,-1),new K(-1,1,1),new K(1,1,1)],Tb=new K,Ul=class{constructor(e){this._renderer=e,this._pingPongRenderTarget=null,this._lodMax=0,this._cubeSize=0,this._lodPlanes=[],this._sizeLods=[],this._sigmas=[],this._blurMaterial=null,this._cubemapMaterial=null,this._equirectMaterial=null,this._compileMaterial(this._blurMaterial)}fromScene(e,t=0,n=.1,r=100,s={}){let{size:c=256,position:l=Tb}=s;Vu=this._renderer.getRenderTarget(),Hu=this._renderer.getActiveCubeFace(),Gu=this._renderer.getActiveMipmapLevel(),Wu=this._renderer.xr.enabled,this._renderer.xr.enabled=!1,this._setSize(c);let u=this._allocateTargets();return u.depthBuffer=!0,this._sceneToCubeUV(e,n,r,u,l),t>0&&this._blur(u,0,0,t),this._applyPMREM(u),this._cleanup(u),u}fromEquirectangular(e,t=null){return this._fromTexture(e,t)}fromCubemap(e,t=null){return this._fromTexture(e,t)}compileCubemapShader(){this._cubemapMaterial===null&&(this._cubemapMaterial=pm(),this._compileMaterial(this._cubemapMaterial))}compileEquirectangularShader(){this._equirectMaterial===null&&(this._equirectMaterial=dm(),this._compileMaterial(this._equirectMaterial))}dispose(){this._dispose(),this._cubemapMaterial!==null&&this._cubemapMaterial.dispose(),this._equirectMaterial!==null&&this._equirectMaterial.dispose()}_setSize(e){this._lodMax=Math.floor(Math.log2(e)),this._cubeSize=Math.pow(2,this._lodMax)}_dispose(){this._blurMaterial!==null&&this._blurMaterial.dispose(),this._pingPongRenderTarget!==null&&this._pingPongRenderTarget.dispose();for(let e=0;e<this._lodPlanes.length;e++)this._lodPlanes[e].dispose()}_cleanup(e){this._renderer.setRenderTarget(Vu,Hu,Gu),this._renderer.xr.enabled=Wu,e.scissorTest=!1,Fl(e,0,0,e.width,e.height)}_fromTexture(e,t){e.mapping===jr||e.mapping===Kr?this._setSize(e.image.length===0?16:e.image[0].width||e.image[0].image.width):this._setSize(e.image.width/4),Vu=this._renderer.getRenderTarget(),Hu=this._renderer.getActiveCubeFace(),Gu=this._renderer.getActiveMipmapLevel(),Wu=this._renderer.xr.enabled,this._renderer.xr.enabled=!1;let n=t||this._allocateTargets();return this._textureToCubeUV(e,n),this._applyPMREM(n),this._cleanup(n),n}_allocateTargets(){let e=3*Math.max(this._cubeSize,112),t=4*this._cubeSize,n={magFilter:Bn,minFilter:Bn,generateMipmaps:!1,type:Xs,format:Rn,colorSpace:Yr,depthBuffer:!1},r=fm(e,t,n);if(this._pingPongRenderTarget===null||this._pingPongRenderTarget.width!==e||this._pingPongRenderTarget.height!==t){this._pingPongRenderTarget!==null&&this._dispose(),this._pingPongRenderTarget=fm(e,t,n);let{_lodMax:s}=this;({sizeLods:this._sizeLods,lodPlanes:this._lodPlanes,sigmas:this._sigmas}=Ab(s)),this._blurMaterial=Cb(s,e,t)}return r}_compileMaterial(e){let t=new kt(this._lodPlanes[0],e);this._renderer.compile(t,zu)}_sceneToCubeUV(e,t,n,r,s){let u=new Sn(90,1,t,n),h=[1,-1,1,1,1,1],p=[1,1,1,-1,-1,-1],f=this._renderer,m=f.autoClear,g=f.toneMapping;f.getClearColor(hm),f.toneMapping=sr,f.autoClear=!1,f.state.buffers.depth.getReversed()&&(f.setRenderTarget(r),f.clearDepth(),f.setRenderTarget(null));let b=new ui({name:"PMREM.Background",side:cn,depthWrite:!1,depthTest:!1}),y=new kt(new br,b),v=!1,T=e.background;T?T.isColor&&(b.color.copy(T),e.background=null,v=!0):(b.color.copy(hm),v=!0);for(let w=0;w<6;w++){let M=w%3;M===0?(u.up.set(0,h[w],0),u.position.set(s.x,s.y,s.z),u.lookAt(s.x+p[w],s.y,s.z)):M===1?(u.up.set(0,0,h[w]),u.position.set(s.x,s.y,s.z),u.lookAt(s.x,s.y+p[w],s.z)):(u.up.set(0,h[w],0),u.position.set(s.x,s.y,s.z),u.lookAt(s.x,s.y,s.z+p[w]));let R=this._cubeSize;Fl(r,M*R,w>2?R:0,R,R),f.setRenderTarget(r),v&&f.render(y,u),f.render(e,u)}y.geometry.dispose(),y.material.dispose(),f.toneMapping=g,f.autoClear=m,e.background=T}_textureToCubeUV(e,t){let n=this._renderer,r=e.mapping===jr||e.mapping===Kr;r?(this._cubemapMaterial===null&&(this._cubemapMaterial=pm()),this._cubemapMaterial.uniforms.flipEnvMap.value=e.isRenderTargetTexture===!1?-1:1):this._equirectMaterial===null&&(this._equirectMaterial=dm());let s=r?this._cubemapMaterial:this._equirectMaterial,c=new kt(this._lodPlanes[0],s),l=s.uniforms;l.envMap.value=e;let u=this._cubeSize;Fl(t,0,0,3*u,2*u),n.setRenderTarget(t),n.render(c,zu)}_applyPMREM(e){let t=this._renderer,n=t.autoClear;t.autoClear=!1;let r=this._lodPlanes.length;for(let s=1;s<r;s++){let c=Math.sqrt(this._sigmas[s]*this._sigmas[s]-this._sigmas[s-1]*this._sigmas[s-1]),l=um[(r-s-1)%um.length];this._blur(e,s-1,s,c,l)}t.autoClear=n}_blur(e,t,n,r,s){let c=this._pingPongRenderTarget;this._halfBlur(e,c,t,n,r,"latitudinal",s),this._halfBlur(c,e,n,n,r,"longitudinal",s)}_halfBlur(e,t,n,r,s,c,l){let u=this._renderer,h=this._blurMaterial;c!=="latitudinal"&&c!=="longitudinal"&&console.error("blur direction must be either latitudinal or longitudinal!");let p=3,f=new kt(this._lodPlanes[r],h),m=h.uniforms,g=this._sizeLods[n]-1,x=isFinite(s)?Math.PI/(2*g):2*Math.PI/(2*is-1),b=s/x,y=isFinite(s)?1+Math.floor(p*b):is;y>is&&console.warn(`sigmaRadians, ${s}, is too large and will clip, as it requested ${y} samples when the maximum is set to ${is}`);let v=[],T=0;for(let O=0;O<is;++O){let F=O/b,P=Math.exp(-F*F/2);v.push(P),O===0?T+=P:O<y&&(T+=2*P)}for(let O=0;O<v.length;O++)v[O]=v[O]/T;m.envMap.value=e.texture,m.samples.value=y,m.weights.value=v,m.latitudinal.value=c==="latitudinal",l&&(m.poleAxis.value=l);let{_lodMax:w}=this;m.dTheta.value=x,m.mipInt.value=w-n;let M=this._sizeLods[r],R=3*M*(r>w-Zs?r-w+Zs:0),C=4*(this._cubeSize-M);Fl(t,R,C,3*M,2*M),u.setRenderTarget(t),u.render(f,zu)}};function Ab(i){let e=[],t=[],n=[],r=i,s=i-Zs+1+lm.length;for(let c=0;c<s;c++){let l=Math.pow(2,r);t.push(l);let u=1/l;c>i-Zs?u=lm[c-i+Zs-1]:c===0&&(u=0),n.push(u);let h=1/(l-2),p=-h,f=1+h,m=[p,p,f,p,f,f,p,p,f,f,p,f],g=6,x=6,b=3,y=2,v=1,T=new Float32Array(b*x*g),w=new Float32Array(y*x*g),M=new Float32Array(v*x*g);for(let C=0;C<g;C++){let O=C%3*2/3-1,F=C>2?0:-1,P=[O,F,0,O+2/3,F,0,O+2/3,F+1,0,O,F,0,O+2/3,F+1,0,O,F+1,0];T.set(P,b*x*C),w.set(m,y*x*C);let A=[C,C,C,C,C,C];M.set(A,v*x*C)}let R=new zt;R.setAttribute("position",new An(T,b)),R.setAttribute("uv",new An(w,y)),R.setAttribute("faceIndex",new An(M,v)),e.push(R),r>Zs&&r--}return{lodPlanes:e,sizeLods:t,sigmas:n}}function fm(i,e,t){let n=new Li(i,e,t);return n.texture.mapping=na,n.texture.name="PMREM.cubeUv",n.scissorTest=!0,n}function Fl(i,e,t,n,r){i.viewport.set(e,t,n,r),i.scissor.set(e,t,n,r)}function Cb(i,e,t){let n=new Float32Array(is),r=new K(0,1,0);return new fi({name:"SphericalGaussianBlur",defines:{n:is,CUBEUV_TEXEL_WIDTH:1/e,CUBEUV_TEXEL_HEIGHT:1/t,CUBEUV_MAX_MIP:`${i}.0`},uniforms:{envMap:{value:null},samples:{value:1},weights:{value:n},latitudinal:{value:!1},dTheta:{value:0},mipInt:{value:0},poleAxis:{value:r}},vertexShader:ef(),fragmentShader:`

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
		`,blending:rr,depthTest:!1,depthWrite:!1})}function dm(){return new fi({name:"EquirectangularToCubeUV",uniforms:{envMap:{value:null}},vertexShader:ef(),fragmentShader:`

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
		`,blending:rr,depthTest:!1,depthWrite:!1})}function pm(){return new fi({name:"CubemapToCubeUV",uniforms:{envMap:{value:null},flipEnvMap:{value:-1}},vertexShader:ef(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			uniform float flipEnvMap;

			varying vec3 vOutputDirection;

			uniform samplerCube envMap;

			void main() {

				gl_FragColor = textureCube( envMap, vec3( flipEnvMap * vOutputDirection.x, vOutputDirection.yz ) );

			}
		`,blending:rr,depthTest:!1,depthWrite:!1})}function ef(){return`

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
	`}function Rb(i){let e=new WeakMap,t=null;function n(l){if(l&&l.isTexture){let u=l.mapping,h=u===$c||u===Yc,p=u===jr||u===Kr;if(h||p){let f=e.get(l),m=f!==void 0?f.texture.pmremVersion:0;if(l.isRenderTargetTexture&&l.pmremVersion!==m)return t===null&&(t=new Ul(i)),f=h?t.fromEquirectangular(l,f):t.fromCubemap(l,f),f.texture.pmremVersion=l.pmremVersion,e.set(l,f),f.texture;if(f!==void 0)return f.texture;{let g=l.image;return h&&g&&g.height>0||p&&g&&r(g)?(t===null&&(t=new Ul(i)),f=h?t.fromEquirectangular(l):t.fromCubemap(l),f.texture.pmremVersion=l.pmremVersion,e.set(l,f),l.addEventListener("dispose",s),f.texture):null}}}return l}function r(l){let u=0,h=6;for(let p=0;p<h;p++)l[p]!==void 0&&u++;return u===h}function s(l){let u=l.target;u.removeEventListener("dispose",s);let h=e.get(u);h!==void 0&&(e.delete(u),h.dispose())}function c(){e=new WeakMap,t!==null&&(t.dispose(),t=null)}return{get:n,dispose:c}}function Pb(i){let e={};function t(n){if(e[n]!==void 0)return e[n];let r;switch(n){case"WEBGL_depth_texture":r=i.getExtension("WEBGL_depth_texture")||i.getExtension("MOZ_WEBGL_depth_texture")||i.getExtension("WEBKIT_WEBGL_depth_texture");break;case"EXT_texture_filter_anisotropic":r=i.getExtension("EXT_texture_filter_anisotropic")||i.getExtension("MOZ_EXT_texture_filter_anisotropic")||i.getExtension("WEBKIT_EXT_texture_filter_anisotropic");break;case"WEBGL_compressed_texture_s3tc":r=i.getExtension("WEBGL_compressed_texture_s3tc")||i.getExtension("MOZ_WEBGL_compressed_texture_s3tc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_s3tc");break;case"WEBGL_compressed_texture_pvrtc":r=i.getExtension("WEBGL_compressed_texture_pvrtc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_pvrtc");break;default:r=i.getExtension(n)}return e[n]=r,r}return{has:function(n){return t(n)!==null},init:function(){t("EXT_color_buffer_float"),t("WEBGL_clip_cull_distance"),t("OES_texture_float_linear"),t("EXT_color_buffer_half_float"),t("WEBGL_multisampled_render_to_texture"),t("WEBGL_render_shared_exponent")},get:function(n){let r=t(n);return r===null&&ks("THREE.WebGLRenderer: "+n+" extension not supported."),r}}}function Ib(i,e,t,n){let r={},s=new WeakMap;function c(f){let m=f.target;m.index!==null&&e.remove(m.index);for(let x in m.attributes)e.remove(m.attributes[x]);m.removeEventListener("dispose",c),delete r[m.id];let g=s.get(m);g&&(e.remove(g),s.delete(m)),n.releaseStatesOfGeometry(m),m.isInstancedBufferGeometry===!0&&delete m._maxInstanceCount,t.memory.geometries--}function l(f,m){return r[m.id]===!0||(m.addEventListener("dispose",c),r[m.id]=!0,t.memory.geometries++),m}function u(f){let m=f.attributes;for(let g in m)e.update(m[g],i.ARRAY_BUFFER)}function h(f){let m=[],g=f.index,x=f.attributes.position,b=0;if(g!==null){let T=g.array;b=g.version;for(let w=0,M=T.length;w<M;w+=3){let R=T[w+0],C=T[w+1],O=T[w+2];m.push(R,C,C,O,O,R)}}else if(x!==void 0){let T=x.array;b=x.version;for(let w=0,M=T.length/3-1;w<M;w+=3){let R=w+0,C=w+1,O=w+2;m.push(R,C,C,O,O,R)}}else return;let y=new(Uu(m)?ko:Oo)(m,1);y.version=b;let v=s.get(f);v&&e.remove(v),s.set(f,y)}function p(f){let m=s.get(f);if(m){let g=f.index;g!==null&&m.version<g.version&&h(f)}else h(f);return s.get(f)}return{get:l,update:u,getWireframeAttribute:p}}function Db(i,e,t){let n;function r(m){n=m}let s,c;function l(m){s=m.type,c=m.bytesPerElement}function u(m,g){i.drawElements(n,g,s,m*c),t.update(g,n,1)}function h(m,g,x){x!==0&&(i.drawElementsInstanced(n,g,s,m*c,x),t.update(g,n,x))}function p(m,g,x){if(x===0)return;e.get("WEBGL_multi_draw").multiDrawElementsWEBGL(n,g,0,s,m,0,x);let y=0;for(let v=0;v<x;v++)y+=g[v];t.update(y,n,1)}function f(m,g,x,b){if(x===0)return;let y=e.get("WEBGL_multi_draw");if(y===null)for(let v=0;v<m.length;v++)h(m[v]/c,g[v],b[v]);else{y.multiDrawElementsInstancedWEBGL(n,g,0,s,m,0,b,0,x);let v=0;for(let T=0;T<x;T++)v+=g[T]*b[T];t.update(v,n,1)}}this.setMode=r,this.setIndex=l,this.render=u,this.renderInstances=h,this.renderMultiDraw=p,this.renderMultiDrawInstances=f}function Fb(i){let e={geometries:0,textures:0},t={frame:0,calls:0,triangles:0,points:0,lines:0};function n(s,c,l){switch(t.calls++,c){case i.TRIANGLES:t.triangles+=l*(s/3);break;case i.LINES:t.lines+=l*(s/2);break;case i.LINE_STRIP:t.lines+=l*(s-1);break;case i.LINE_LOOP:t.lines+=l*s;break;case i.POINTS:t.points+=l*s;break;default:console.error("THREE.WebGLInfo: Unknown draw mode:",c);break}}function r(){t.calls=0,t.triangles=0,t.points=0,t.lines=0}return{memory:e,render:t,programs:null,autoReset:!0,reset:r,update:n}}function Lb(i,e,t){let n=new WeakMap,r=new Pt;function s(c,l,u){let h=c.morphTargetInfluences,p=l.morphAttributes.position||l.morphAttributes.normal||l.morphAttributes.color,f=p!==void 0?p.length:0,m=n.get(l);if(m===void 0||m.count!==f){let P=function(){O.dispose(),n.delete(l),l.removeEventListener("dispose",P)};m!==void 0&&m.texture.dispose();let g=l.morphAttributes.position!==void 0,x=l.morphAttributes.normal!==void 0,b=l.morphAttributes.color!==void 0,y=l.morphAttributes.position||[],v=l.morphAttributes.normal||[],T=l.morphAttributes.color||[],w=0;g===!0&&(w=1),x===!0&&(w=2),b===!0&&(w=3);let M=l.attributes.position.count*w,R=1;M>e.maxTextureSize&&(R=Math.ceil(M/e.maxTextureSize),M=e.maxTextureSize);let C=new Float32Array(M*R*4*f),O=new Lo(C,M,R,f);O.type=mi,O.needsUpdate=!0;let F=w*4;for(let A=0;A<f;A++){let B=y[A],U=v[A],H=T[A],W=M*R*4*A;for(let Y=0;Y<B.count;Y++){let q=Y*F;g===!0&&(r.fromBufferAttribute(B,Y),C[W+q+0]=r.x,C[W+q+1]=r.y,C[W+q+2]=r.z,C[W+q+3]=0),x===!0&&(r.fromBufferAttribute(U,Y),C[W+q+4]=r.x,C[W+q+5]=r.y,C[W+q+6]=r.z,C[W+q+7]=0),b===!0&&(r.fromBufferAttribute(H,Y),C[W+q+8]=r.x,C[W+q+9]=r.y,C[W+q+10]=r.z,C[W+q+11]=H.itemSize===4?r.w:1)}}m={count:f,texture:O,size:new dt(M,R)},n.set(l,m),l.addEventListener("dispose",P)}if(c.isInstancedMesh===!0&&c.morphTexture!==null)u.getUniforms().setValue(i,"morphTexture",c.morphTexture,t);else{let g=0;for(let b=0;b<h.length;b++)g+=h[b];let x=l.morphTargetsRelative?1:1-g;u.getUniforms().setValue(i,"morphTargetBaseInfluence",x),u.getUniforms().setValue(i,"morphTargetInfluences",h)}u.getUniforms().setValue(i,"morphTargetsTexture",m.texture,t),u.getUniforms().setValue(i,"morphTargetsTextureSize",m.size)}return{update:s}}function Ub(i,e,t,n){let r=new WeakMap;function s(u){let h=n.render.frame,p=u.geometry,f=e.get(u,p);if(r.get(f)!==h&&(e.update(f),r.set(f,h)),u.isInstancedMesh&&(u.hasEventListener("dispose",l)===!1&&u.addEventListener("dispose",l),r.get(u)!==h&&(t.update(u.instanceMatrix,i.ARRAY_BUFFER),u.instanceColor!==null&&t.update(u.instanceColor,i.ARRAY_BUFFER),r.set(u,h))),u.isSkinnedMesh){let m=u.skeleton;r.get(m)!==h&&(m.update(),r.set(m,h))}return f}function c(){r=new WeakMap}function l(u){let h=u.target;h.removeEventListener("dispose",l),t.remove(h.instanceMatrix),h.instanceColor!==null&&t.remove(h.instanceColor)}return{update:s,dispose:c}}var Lm=new bn,mm=new Xo(1,1),Um=new Lo,Nm=new bc,Om=new zo,gm=[],_m=[],vm=new Float32Array(16),ym=new Float32Array(9),xm=new Float32Array(4);function js(i,e,t){let n=i[0];if(n<=0||n>0)return i;let r=e*t,s=gm[r];if(s===void 0&&(s=new Float32Array(r),gm[r]=s),e!==0){n.toArray(s,0);for(let c=1,l=0;c!==e;++c)l+=t,i[c].toArray(s,l)}return s}function $t(i,e){if(i.length!==e.length)return!1;for(let t=0,n=i.length;t<n;t++)if(i[t]!==e[t])return!1;return!0}function Yt(i,e){for(let t=0,n=e.length;t<n;t++)i[t]=e[t]}function Nl(i,e){let t=_m[e];t===void 0&&(t=new Int32Array(e),_m[e]=t);for(let n=0;n!==e;++n)t[n]=i.allocateTextureUnit();return t}function Nb(i,e){let t=this.cache;t[0]!==e&&(i.uniform1f(this.addr,e),t[0]=e)}function Ob(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2f(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if($t(t,e))return;i.uniform2fv(this.addr,e),Yt(t,e)}}function kb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3f(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else if(e.r!==void 0)(t[0]!==e.r||t[1]!==e.g||t[2]!==e.b)&&(i.uniform3f(this.addr,e.r,e.g,e.b),t[0]=e.r,t[1]=e.g,t[2]=e.b);else{if($t(t,e))return;i.uniform3fv(this.addr,e),Yt(t,e)}}function Bb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4f(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if($t(t,e))return;i.uniform4fv(this.addr,e),Yt(t,e)}}function zb(i,e){let t=this.cache,n=e.elements;if(n===void 0){if($t(t,e))return;i.uniformMatrix2fv(this.addr,!1,e),Yt(t,e)}else{if($t(t,n))return;xm.set(n),i.uniformMatrix2fv(this.addr,!1,xm),Yt(t,n)}}function Vb(i,e){let t=this.cache,n=e.elements;if(n===void 0){if($t(t,e))return;i.uniformMatrix3fv(this.addr,!1,e),Yt(t,e)}else{if($t(t,n))return;ym.set(n),i.uniformMatrix3fv(this.addr,!1,ym),Yt(t,n)}}function Hb(i,e){let t=this.cache,n=e.elements;if(n===void 0){if($t(t,e))return;i.uniformMatrix4fv(this.addr,!1,e),Yt(t,e)}else{if($t(t,n))return;vm.set(n),i.uniformMatrix4fv(this.addr,!1,vm),Yt(t,n)}}function Gb(i,e){let t=this.cache;t[0]!==e&&(i.uniform1i(this.addr,e),t[0]=e)}function Wb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2i(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if($t(t,e))return;i.uniform2iv(this.addr,e),Yt(t,e)}}function Xb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3i(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else{if($t(t,e))return;i.uniform3iv(this.addr,e),Yt(t,e)}}function qb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4i(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if($t(t,e))return;i.uniform4iv(this.addr,e),Yt(t,e)}}function $b(i,e){let t=this.cache;t[0]!==e&&(i.uniform1ui(this.addr,e),t[0]=e)}function Yb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2ui(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if($t(t,e))return;i.uniform2uiv(this.addr,e),Yt(t,e)}}function Zb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3ui(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else{if($t(t,e))return;i.uniform3uiv(this.addr,e),Yt(t,e)}}function Jb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4ui(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if($t(t,e))return;i.uniform4uiv(this.addr,e),Yt(t,e)}}function jb(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r);let s;this.type===i.SAMPLER_2D_SHADOW?(mm.compareFunction=Fu,s=mm):s=Lm,t.setTexture2D(e||s,r)}function Kb(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),t.setTexture3D(e||Nm,r)}function Qb(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),t.setTextureCube(e||Om,r)}function eM(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),t.setTexture2DArray(e||Um,r)}function tM(i){switch(i){case 5126:return Nb;case 35664:return Ob;case 35665:return kb;case 35666:return Bb;case 35674:return zb;case 35675:return Vb;case 35676:return Hb;case 5124:case 35670:return Gb;case 35667:case 35671:return Wb;case 35668:case 35672:return Xb;case 35669:case 35673:return qb;case 5125:return $b;case 36294:return Yb;case 36295:return Zb;case 36296:return Jb;case 35678:case 36198:case 36298:case 36306:case 35682:return jb;case 35679:case 36299:case 36307:return Kb;case 35680:case 36300:case 36308:case 36293:return Qb;case 36289:case 36303:case 36311:case 36292:return eM}}function nM(i,e){i.uniform1fv(this.addr,e)}function iM(i,e){let t=js(e,this.size,2);i.uniform2fv(this.addr,t)}function rM(i,e){let t=js(e,this.size,3);i.uniform3fv(this.addr,t)}function sM(i,e){let t=js(e,this.size,4);i.uniform4fv(this.addr,t)}function oM(i,e){let t=js(e,this.size,4);i.uniformMatrix2fv(this.addr,!1,t)}function aM(i,e){let t=js(e,this.size,9);i.uniformMatrix3fv(this.addr,!1,t)}function cM(i,e){let t=js(e,this.size,16);i.uniformMatrix4fv(this.addr,!1,t)}function lM(i,e){i.uniform1iv(this.addr,e)}function hM(i,e){i.uniform2iv(this.addr,e)}function uM(i,e){i.uniform3iv(this.addr,e)}function fM(i,e){i.uniform4iv(this.addr,e)}function dM(i,e){i.uniform1uiv(this.addr,e)}function pM(i,e){i.uniform2uiv(this.addr,e)}function mM(i,e){i.uniform3uiv(this.addr,e)}function gM(i,e){i.uniform4uiv(this.addr,e)}function _M(i,e,t){let n=this.cache,r=e.length,s=Nl(t,r);$t(n,s)||(i.uniform1iv(this.addr,s),Yt(n,s));for(let c=0;c!==r;++c)t.setTexture2D(e[c]||Lm,s[c])}function vM(i,e,t){let n=this.cache,r=e.length,s=Nl(t,r);$t(n,s)||(i.uniform1iv(this.addr,s),Yt(n,s));for(let c=0;c!==r;++c)t.setTexture3D(e[c]||Nm,s[c])}function yM(i,e,t){let n=this.cache,r=e.length,s=Nl(t,r);$t(n,s)||(i.uniform1iv(this.addr,s),Yt(n,s));for(let c=0;c!==r;++c)t.setTextureCube(e[c]||Om,s[c])}function xM(i,e,t){let n=this.cache,r=e.length,s=Nl(t,r);$t(n,s)||(i.uniform1iv(this.addr,s),Yt(n,s));for(let c=0;c!==r;++c)t.setTexture2DArray(e[c]||Um,s[c])}function SM(i){switch(i){case 5126:return nM;case 35664:return iM;case 35665:return rM;case 35666:return sM;case 35674:return oM;case 35675:return aM;case 35676:return cM;case 5124:case 35670:return lM;case 35667:case 35671:return hM;case 35668:case 35672:return uM;case 35669:case 35673:return fM;case 5125:return dM;case 36294:return pM;case 36295:return mM;case 36296:return gM;case 35678:case 36198:case 36298:case 36306:case 35682:return _M;case 35679:case 36299:case 36307:return vM;case 35680:case 36300:case 36308:case 36293:return yM;case 36289:case 36303:case 36311:case 36292:return xM}}var qu=class{constructor(e,t,n){this.id=e,this.addr=n,this.cache=[],this.type=t.type,this.setValue=tM(t.type)}},$u=class{constructor(e,t,n){this.id=e,this.addr=n,this.cache=[],this.type=t.type,this.size=t.size,this.setValue=SM(t.type)}},Yu=class{constructor(e){this.id=e,this.seq=[],this.map={}}setValue(e,t,n){let r=this.seq;for(let s=0,c=r.length;s!==c;++s){let l=r[s];l.setValue(e,t[l.id],n)}}},Xu=/(\w+)(\])?(\[|\.)?/g;function Sm(i,e){i.seq.push(e),i.map[e.id]=e}function bM(i,e,t){let n=i.name,r=n.length;for(Xu.lastIndex=0;;){let s=Xu.exec(n),c=Xu.lastIndex,l=s[1],u=s[2]==="]",h=s[3];if(u&&(l=l|0),h===void 0||h==="["&&c+2===r){Sm(t,h===void 0?new qu(l,i,e):new $u(l,i,e));break}else{let f=t.map[l];f===void 0&&(f=new Yu(l),Sm(t,f)),t=f}}}var Js=class{constructor(e,t){this.seq=[],this.map={};let n=e.getProgramParameter(t,e.ACTIVE_UNIFORMS);for(let r=0;r<n;++r){let s=e.getActiveUniform(t,r),c=e.getUniformLocation(t,s.name);bM(s,c,this)}}setValue(e,t,n,r){let s=this.map[t];s!==void 0&&s.setValue(e,n,r)}setOptional(e,t,n){let r=t[n];r!==void 0&&this.setValue(e,n,r)}static upload(e,t,n,r){for(let s=0,c=t.length;s!==c;++s){let l=t[s],u=n[l.id];u.needsUpdate!==!1&&l.setValue(e,u.value,r)}}static seqWithValue(e,t){let n=[];for(let r=0,s=e.length;r!==s;++r){let c=e[r];c.id in t&&n.push(c)}return n}};function bm(i,e,t){let n=i.createShader(e);return i.shaderSource(n,t),i.compileShader(n),n}var MM=37297,wM=0;function EM(i,e){let t=i.split(`
`),n=[],r=Math.max(e-6,0),s=Math.min(e+6,t.length);for(let c=r;c<s;c++){let l=c+1;n.push(`${l===e?">":" "} ${l}: ${t[c]}`)}return n.join(`
`)}var Mm=new ft;function TM(i){wt._getMatrix(Mm,wt.workingColorSpace,i);let e=`mat3( ${Mm.elements.map(t=>t.toFixed(4))} )`;switch(wt.getTransfer(i)){case Io:return[e,"LinearTransferOETF"];case It:return[e,"sRGBTransferOETF"];default:return console.warn("THREE.WebGLProgram: Unsupported color space: ",i),[e,"LinearTransferOETF"]}}function wm(i,e,t){let n=i.getShaderParameter(e,i.COMPILE_STATUS),s=(i.getShaderInfoLog(e)||"").trim();if(n&&s==="")return"";let c=/ERROR: 0:(\d+)/.exec(s);if(c){let l=parseInt(c[1]);return t.toUpperCase()+`

`+s+`

`+EM(i.getShaderSource(e),l)}else return s}function AM(i,e){let t=TM(e);return[`vec4 ${i}( vec4 value ) {`,`	return ${t[1]}( vec4( value.rgb * ${t[0]}, value.a ) );`,"}"].join(`
`)}function CM(i,e){let t;switch(e){case zp:t="Linear";break;case Vp:t="Reinhard";break;case Hp:t="Cineon";break;case Gp:t="ACESFilmic";break;case Xp:t="AgX";break;case qp:t="Neutral";break;case Wp:t="Custom";break;default:console.warn("THREE.WebGLProgram: Unsupported toneMapping:",e),t="Linear"}return"vec3 "+i+"( vec3 color ) { return "+t+"ToneMapping( color ); }"}var Ll=new K;function RM(){wt.getLuminanceCoefficients(Ll);let i=Ll.x.toFixed(4),e=Ll.y.toFixed(4),t=Ll.z.toFixed(4);return["float luminance( const in vec3 rgb ) {",`	const vec3 weights = vec3( ${i}, ${e}, ${t} );`,"	return dot( weights, rgb );","}"].join(`
`)}function PM(i){return[i.extensionClipCullDistance?"#extension GL_ANGLE_clip_cull_distance : require":"",i.extensionMultiDraw?"#extension GL_ANGLE_multi_draw : require":""].filter(la).join(`
`)}function IM(i){let e=[];for(let t in i){let n=i[t];n!==!1&&e.push("#define "+t+" "+n)}return e.join(`
`)}function DM(i,e){let t={},n=i.getProgramParameter(e,i.ACTIVE_ATTRIBUTES);for(let r=0;r<n;r++){let s=i.getActiveAttrib(e,r),c=s.name,l=1;s.type===i.FLOAT_MAT2&&(l=2),s.type===i.FLOAT_MAT3&&(l=3),s.type===i.FLOAT_MAT4&&(l=4),t[c]={type:s.type,location:i.getAttribLocation(e,c),locationSize:l}}return t}function la(i){return i!==""}function Em(i,e){let t=e.numSpotLightShadows+e.numSpotLightMaps-e.numSpotLightShadowsWithMaps;return i.replace(/NUM_DIR_LIGHTS/g,e.numDirLights).replace(/NUM_SPOT_LIGHTS/g,e.numSpotLights).replace(/NUM_SPOT_LIGHT_MAPS/g,e.numSpotLightMaps).replace(/NUM_SPOT_LIGHT_COORDS/g,t).replace(/NUM_RECT_AREA_LIGHTS/g,e.numRectAreaLights).replace(/NUM_POINT_LIGHTS/g,e.numPointLights).replace(/NUM_HEMI_LIGHTS/g,e.numHemiLights).replace(/NUM_DIR_LIGHT_SHADOWS/g,e.numDirLightShadows).replace(/NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS/g,e.numSpotLightShadowsWithMaps).replace(/NUM_SPOT_LIGHT_SHADOWS/g,e.numSpotLightShadows).replace(/NUM_POINT_LIGHT_SHADOWS/g,e.numPointLightShadows)}function Tm(i,e){return i.replace(/NUM_CLIPPING_PLANES/g,e.numClippingPlanes).replace(/UNION_CLIPPING_PLANES/g,e.numClippingPlanes-e.numClipIntersection)}var FM=/^[ \t]*#include +<([\w\d./]+)>/gm;function Zu(i){return i.replace(FM,UM)}var LM=new Map;function UM(i,e){let t=pt[e];if(t===void 0){let n=LM.get(e);if(n!==void 0)t=pt[n],console.warn('THREE.WebGLRenderer: Shader chunk "%s" has been deprecated. Use "%s" instead.',e,n);else throw new Error("Can not resolve #include <"+e+">")}return Zu(t)}var NM=/#pragma unroll_loop_start\s+for\s*\(\s*int\s+i\s*=\s*(\d+)\s*;\s*i\s*<\s*(\d+)\s*;\s*i\s*\+\+\s*\)\s*{([\s\S]+?)}\s+#pragma unroll_loop_end/g;function Am(i){return i.replace(NM,OM)}function OM(i,e,t,n){let r="";for(let s=parseInt(e);s<parseInt(t);s++)r+=n.replace(/\[\s*i\s*\]/g,"[ "+s+" ]").replace(/UNROLLED_LOOP_INDEX/g,s);return r}function Cm(i){let e=`precision ${i.precision} float;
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
	`;return i.precision==="highp"?e+=`
#define HIGH_PRECISION`:i.precision==="mediump"?e+=`
#define MEDIUM_PRECISION`:i.precision==="lowp"&&(e+=`
#define LOW_PRECISION`),e}function kM(i){let e="SHADOWMAP_TYPE_BASIC";return i.shadowMapType===Su?e="SHADOWMAP_TYPE_PCF":i.shadowMapType===yp?e="SHADOWMAP_TYPE_PCF_SOFT":i.shadowMapType===Oi&&(e="SHADOWMAP_TYPE_VSM"),e}function BM(i){let e="ENVMAP_TYPE_CUBE";if(i.envMap)switch(i.envMapMode){case jr:case Kr:e="ENVMAP_TYPE_CUBE";break;case na:e="ENVMAP_TYPE_CUBE_UV";break}return e}function zM(i){let e="ENVMAP_MODE_REFLECTION";return i.envMap&&i.envMapMode===Kr&&(e="ENVMAP_MODE_REFRACTION"),e}function VM(i){let e="ENVMAP_BLENDING_NONE";if(i.envMap)switch(i.combine){case qc:e="ENVMAP_BLENDING_MULTIPLY";break;case kp:e="ENVMAP_BLENDING_MIX";break;case Bp:e="ENVMAP_BLENDING_ADD";break}return e}function HM(i){let e=i.envMapCubeUVHeight;if(e===null)return null;let t=Math.log2(e)-2,n=1/e;return{texelWidth:1/(3*Math.max(Math.pow(2,t),112)),texelHeight:n,maxMip:t}}function GM(i,e,t,n){let r=i.getContext(),s=t.defines,c=t.vertexShader,l=t.fragmentShader,u=kM(t),h=BM(t),p=zM(t),f=VM(t),m=HM(t),g=PM(t),x=IM(s),b=r.createProgram(),y,v,T=t.glslVersion?"#version "+t.glslVersion+`
`:"";t.isRawShaderMaterial?(y=["#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x].filter(la).join(`
`),y.length>0&&(y+=`
`),v=["#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x].filter(la).join(`
`),v.length>0&&(v+=`
`)):(y=[Cm(t),"#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x,t.extensionClipCullDistance?"#define USE_CLIP_DISTANCE":"",t.batching?"#define USE_BATCHING":"",t.batchingColor?"#define USE_BATCHING_COLOR":"",t.instancing?"#define USE_INSTANCING":"",t.instancingColor?"#define USE_INSTANCING_COLOR":"",t.instancingMorph?"#define USE_INSTANCING_MORPH":"",t.useFog&&t.fog?"#define USE_FOG":"",t.useFog&&t.fogExp2?"#define FOG_EXP2":"",t.map?"#define USE_MAP":"",t.envMap?"#define USE_ENVMAP":"",t.envMap?"#define "+p:"",t.lightMap?"#define USE_LIGHTMAP":"",t.aoMap?"#define USE_AOMAP":"",t.bumpMap?"#define USE_BUMPMAP":"",t.normalMap?"#define USE_NORMALMAP":"",t.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",t.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",t.displacementMap?"#define USE_DISPLACEMENTMAP":"",t.emissiveMap?"#define USE_EMISSIVEMAP":"",t.anisotropy?"#define USE_ANISOTROPY":"",t.anisotropyMap?"#define USE_ANISOTROPYMAP":"",t.clearcoatMap?"#define USE_CLEARCOATMAP":"",t.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",t.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",t.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",t.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",t.specularMap?"#define USE_SPECULARMAP":"",t.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",t.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",t.roughnessMap?"#define USE_ROUGHNESSMAP":"",t.metalnessMap?"#define USE_METALNESSMAP":"",t.alphaMap?"#define USE_ALPHAMAP":"",t.alphaHash?"#define USE_ALPHAHASH":"",t.transmission?"#define USE_TRANSMISSION":"",t.transmissionMap?"#define USE_TRANSMISSIONMAP":"",t.thicknessMap?"#define USE_THICKNESSMAP":"",t.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",t.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",t.mapUv?"#define MAP_UV "+t.mapUv:"",t.alphaMapUv?"#define ALPHAMAP_UV "+t.alphaMapUv:"",t.lightMapUv?"#define LIGHTMAP_UV "+t.lightMapUv:"",t.aoMapUv?"#define AOMAP_UV "+t.aoMapUv:"",t.emissiveMapUv?"#define EMISSIVEMAP_UV "+t.emissiveMapUv:"",t.bumpMapUv?"#define BUMPMAP_UV "+t.bumpMapUv:"",t.normalMapUv?"#define NORMALMAP_UV "+t.normalMapUv:"",t.displacementMapUv?"#define DISPLACEMENTMAP_UV "+t.displacementMapUv:"",t.metalnessMapUv?"#define METALNESSMAP_UV "+t.metalnessMapUv:"",t.roughnessMapUv?"#define ROUGHNESSMAP_UV "+t.roughnessMapUv:"",t.anisotropyMapUv?"#define ANISOTROPYMAP_UV "+t.anisotropyMapUv:"",t.clearcoatMapUv?"#define CLEARCOATMAP_UV "+t.clearcoatMapUv:"",t.clearcoatNormalMapUv?"#define CLEARCOAT_NORMALMAP_UV "+t.clearcoatNormalMapUv:"",t.clearcoatRoughnessMapUv?"#define CLEARCOAT_ROUGHNESSMAP_UV "+t.clearcoatRoughnessMapUv:"",t.iridescenceMapUv?"#define IRIDESCENCEMAP_UV "+t.iridescenceMapUv:"",t.iridescenceThicknessMapUv?"#define IRIDESCENCE_THICKNESSMAP_UV "+t.iridescenceThicknessMapUv:"",t.sheenColorMapUv?"#define SHEEN_COLORMAP_UV "+t.sheenColorMapUv:"",t.sheenRoughnessMapUv?"#define SHEEN_ROUGHNESSMAP_UV "+t.sheenRoughnessMapUv:"",t.specularMapUv?"#define SPECULARMAP_UV "+t.specularMapUv:"",t.specularColorMapUv?"#define SPECULAR_COLORMAP_UV "+t.specularColorMapUv:"",t.specularIntensityMapUv?"#define SPECULAR_INTENSITYMAP_UV "+t.specularIntensityMapUv:"",t.transmissionMapUv?"#define TRANSMISSIONMAP_UV "+t.transmissionMapUv:"",t.thicknessMapUv?"#define THICKNESSMAP_UV "+t.thicknessMapUv:"",t.vertexTangents&&t.flatShading===!1?"#define USE_TANGENT":"",t.vertexColors?"#define USE_COLOR":"",t.vertexAlphas?"#define USE_COLOR_ALPHA":"",t.vertexUv1s?"#define USE_UV1":"",t.vertexUv2s?"#define USE_UV2":"",t.vertexUv3s?"#define USE_UV3":"",t.pointsUvs?"#define USE_POINTS_UV":"",t.flatShading?"#define FLAT_SHADED":"",t.skinning?"#define USE_SKINNING":"",t.morphTargets?"#define USE_MORPHTARGETS":"",t.morphNormals&&t.flatShading===!1?"#define USE_MORPHNORMALS":"",t.morphColors?"#define USE_MORPHCOLORS":"",t.morphTargetsCount>0?"#define MORPHTARGETS_TEXTURE_STRIDE "+t.morphTextureStride:"",t.morphTargetsCount>0?"#define MORPHTARGETS_COUNT "+t.morphTargetsCount:"",t.doubleSided?"#define DOUBLE_SIDED":"",t.flipSided?"#define FLIP_SIDED":"",t.shadowMapEnabled?"#define USE_SHADOWMAP":"",t.shadowMapEnabled?"#define "+u:"",t.sizeAttenuation?"#define USE_SIZEATTENUATION":"",t.numLightProbes>0?"#define USE_LIGHT_PROBES":"",t.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",t.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 modelMatrix;","uniform mat4 modelViewMatrix;","uniform mat4 projectionMatrix;","uniform mat4 viewMatrix;","uniform mat3 normalMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;","#ifdef USE_INSTANCING","	attribute mat4 instanceMatrix;","#endif","#ifdef USE_INSTANCING_COLOR","	attribute vec3 instanceColor;","#endif","#ifdef USE_INSTANCING_MORPH","	uniform sampler2D morphTexture;","#endif","attribute vec3 position;","attribute vec3 normal;","attribute vec2 uv;","#ifdef USE_UV1","	attribute vec2 uv1;","#endif","#ifdef USE_UV2","	attribute vec2 uv2;","#endif","#ifdef USE_UV3","	attribute vec2 uv3;","#endif","#ifdef USE_TANGENT","	attribute vec4 tangent;","#endif","#if defined( USE_COLOR_ALPHA )","	attribute vec4 color;","#elif defined( USE_COLOR )","	attribute vec3 color;","#endif","#ifdef USE_SKINNING","	attribute vec4 skinIndex;","	attribute vec4 skinWeight;","#endif",`
`].filter(la).join(`
`),v=[Cm(t),"#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x,t.useFog&&t.fog?"#define USE_FOG":"",t.useFog&&t.fogExp2?"#define FOG_EXP2":"",t.alphaToCoverage?"#define ALPHA_TO_COVERAGE":"",t.map?"#define USE_MAP":"",t.matcap?"#define USE_MATCAP":"",t.envMap?"#define USE_ENVMAP":"",t.envMap?"#define "+h:"",t.envMap?"#define "+p:"",t.envMap?"#define "+f:"",m?"#define CUBEUV_TEXEL_WIDTH "+m.texelWidth:"",m?"#define CUBEUV_TEXEL_HEIGHT "+m.texelHeight:"",m?"#define CUBEUV_MAX_MIP "+m.maxMip+".0":"",t.lightMap?"#define USE_LIGHTMAP":"",t.aoMap?"#define USE_AOMAP":"",t.bumpMap?"#define USE_BUMPMAP":"",t.normalMap?"#define USE_NORMALMAP":"",t.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",t.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",t.emissiveMap?"#define USE_EMISSIVEMAP":"",t.anisotropy?"#define USE_ANISOTROPY":"",t.anisotropyMap?"#define USE_ANISOTROPYMAP":"",t.clearcoat?"#define USE_CLEARCOAT":"",t.clearcoatMap?"#define USE_CLEARCOATMAP":"",t.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",t.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",t.dispersion?"#define USE_DISPERSION":"",t.iridescence?"#define USE_IRIDESCENCE":"",t.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",t.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",t.specularMap?"#define USE_SPECULARMAP":"",t.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",t.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",t.roughnessMap?"#define USE_ROUGHNESSMAP":"",t.metalnessMap?"#define USE_METALNESSMAP":"",t.alphaMap?"#define USE_ALPHAMAP":"",t.alphaTest?"#define USE_ALPHATEST":"",t.alphaHash?"#define USE_ALPHAHASH":"",t.sheen?"#define USE_SHEEN":"",t.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",t.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",t.transmission?"#define USE_TRANSMISSION":"",t.transmissionMap?"#define USE_TRANSMISSIONMAP":"",t.thicknessMap?"#define USE_THICKNESSMAP":"",t.vertexTangents&&t.flatShading===!1?"#define USE_TANGENT":"",t.vertexColors||t.instancingColor||t.batchingColor?"#define USE_COLOR":"",t.vertexAlphas?"#define USE_COLOR_ALPHA":"",t.vertexUv1s?"#define USE_UV1":"",t.vertexUv2s?"#define USE_UV2":"",t.vertexUv3s?"#define USE_UV3":"",t.pointsUvs?"#define USE_POINTS_UV":"",t.gradientMap?"#define USE_GRADIENTMAP":"",t.flatShading?"#define FLAT_SHADED":"",t.doubleSided?"#define DOUBLE_SIDED":"",t.flipSided?"#define FLIP_SIDED":"",t.shadowMapEnabled?"#define USE_SHADOWMAP":"",t.shadowMapEnabled?"#define "+u:"",t.premultipliedAlpha?"#define PREMULTIPLIED_ALPHA":"",t.numLightProbes>0?"#define USE_LIGHT_PROBES":"",t.decodeVideoTexture?"#define DECODE_VIDEO_TEXTURE":"",t.decodeVideoTextureEmissive?"#define DECODE_VIDEO_TEXTURE_EMISSIVE":"",t.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",t.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 viewMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;",t.toneMapping!==sr?"#define TONE_MAPPING":"",t.toneMapping!==sr?pt.tonemapping_pars_fragment:"",t.toneMapping!==sr?CM("toneMapping",t.toneMapping):"",t.dithering?"#define DITHERING":"",t.opaque?"#define OPAQUE":"",pt.colorspace_pars_fragment,AM("linearToOutputTexel",t.outputColorSpace),RM(),t.useDepthPacking?"#define DEPTH_PACKING "+t.depthPacking:"",`
`].filter(la).join(`
`)),c=Zu(c),c=Em(c,t),c=Tm(c,t),l=Zu(l),l=Em(l,t),l=Tm(l,t),c=Am(c),l=Am(l),t.isRawShaderMaterial!==!0&&(T=`#version 300 es
`,y=[g,"#define attribute in","#define varying out","#define texture2D texture"].join(`
`)+`
`+y,v=["#define varying in",t.glslVersion===Lu?"":"layout(location = 0) out highp vec4 pc_fragColor;",t.glslVersion===Lu?"":"#define gl_FragColor pc_fragColor","#define gl_FragDepthEXT gl_FragDepth","#define texture2D texture","#define textureCube texture","#define texture2DProj textureProj","#define texture2DLodEXT textureLod","#define texture2DProjLodEXT textureProjLod","#define textureCubeLodEXT textureLod","#define texture2DGradEXT textureGrad","#define texture2DProjGradEXT textureProjGrad","#define textureCubeGradEXT textureGrad"].join(`
`)+`
`+v);let w=T+y+c,M=T+v+l,R=bm(r,r.VERTEX_SHADER,w),C=bm(r,r.FRAGMENT_SHADER,M);r.attachShader(b,R),r.attachShader(b,C),t.index0AttributeName!==void 0?r.bindAttribLocation(b,0,t.index0AttributeName):t.morphTargets===!0&&r.bindAttribLocation(b,0,"position"),r.linkProgram(b);function O(B){if(i.debug.checkShaderErrors){let U=r.getProgramInfoLog(b)||"",H=r.getShaderInfoLog(R)||"",W=r.getShaderInfoLog(C)||"",Y=U.trim(),q=H.trim(),$=W.trim(),G=!0,j=!0;if(r.getProgramParameter(b,r.LINK_STATUS)===!1)if(G=!1,typeof i.debug.onShaderError=="function")i.debug.onShaderError(r,b,R,C);else{let ie=wm(r,R,"vertex"),ge=wm(r,C,"fragment");console.error("THREE.WebGLProgram: Shader Error "+r.getError()+" - VALIDATE_STATUS "+r.getProgramParameter(b,r.VALIDATE_STATUS)+`

Material Name: `+B.name+`
Material Type: `+B.type+`

Program Info Log: `+Y+`
`+ie+`
`+ge)}else Y!==""?console.warn("THREE.WebGLProgram: Program Info Log:",Y):(q===""||$==="")&&(j=!1);j&&(B.diagnostics={runnable:G,programLog:Y,vertexShader:{log:q,prefix:y},fragmentShader:{log:$,prefix:v}})}r.deleteShader(R),r.deleteShader(C),F=new Js(r,b),P=DM(r,b)}let F;this.getUniforms=function(){return F===void 0&&O(this),F};let P;this.getAttributes=function(){return P===void 0&&O(this),P};let A=t.rendererExtensionParallelShaderCompile===!1;return this.isReady=function(){return A===!1&&(A=r.getProgramParameter(b,MM)),A},this.destroy=function(){n.releaseStatesOfProgram(this),r.deleteProgram(b),this.program=void 0},this.type=t.shaderType,this.name=t.shaderName,this.id=wM++,this.cacheKey=e,this.usedTimes=1,this.program=b,this.vertexShader=R,this.fragmentShader=C,this}var WM=0,Ju=class{constructor(){this.shaderCache=new Map,this.materialCache=new Map}update(e){let t=e.vertexShader,n=e.fragmentShader,r=this._getShaderStage(t),s=this._getShaderStage(n),c=this._getShaderCacheForMaterial(e);return c.has(r)===!1&&(c.add(r),r.usedTimes++),c.has(s)===!1&&(c.add(s),s.usedTimes++),this}remove(e){let t=this.materialCache.get(e);for(let n of t)n.usedTimes--,n.usedTimes===0&&this.shaderCache.delete(n.code);return this.materialCache.delete(e),this}getVertexShaderID(e){return this._getShaderStage(e.vertexShader).id}getFragmentShaderID(e){return this._getShaderStage(e.fragmentShader).id}dispose(){this.shaderCache.clear(),this.materialCache.clear()}_getShaderCacheForMaterial(e){let t=this.materialCache,n=t.get(e);return n===void 0&&(n=new Set,t.set(e,n)),n}_getShaderStage(e){let t=this.shaderCache,n=t.get(e);return n===void 0&&(n=new ju(e),t.set(e,n)),n}},ju=class{constructor(e){this.id=WM++,this.code=e,this.usedTimes=0}};function XM(i,e,t,n,r,s,c){let l=new No,u=new Ju,h=new Set,p=[],f=r.logarithmicDepthBuffer,m=r.vertexTextures,g=r.precision,x={MeshDepthMaterial:"depth",MeshDistanceMaterial:"distanceRGBA",MeshNormalMaterial:"normal",MeshBasicMaterial:"basic",MeshLambertMaterial:"lambert",MeshPhongMaterial:"phong",MeshToonMaterial:"toon",MeshStandardMaterial:"physical",MeshPhysicalMaterial:"physical",MeshMatcapMaterial:"matcap",LineBasicMaterial:"basic",LineDashedMaterial:"dashed",PointsMaterial:"points",ShadowMaterial:"shadow",SpriteMaterial:"sprite"};function b(P){return h.add(P),P===0?"uv":`uv${P}`}function y(P,A,B,U,H){let W=U.fog,Y=H.geometry,q=P.isMeshStandardMaterial?U.environment:null,$=(P.isMeshStandardMaterial?t:e).get(P.envMap||q),G=$&&$.mapping===na?$.image.height:null,j=x[P.type];P.precision!==null&&(g=r.getMaxPrecision(P.precision),g!==P.precision&&console.warn("THREE.WebGLProgram.getParameters:",P.precision,"not supported, using",g,"instead."));let ie=Y.morphAttributes.position||Y.morphAttributes.normal||Y.morphAttributes.color,ge=ie!==void 0?ie.length:0,De=0;Y.morphAttributes.position!==void 0&&(De=1),Y.morphAttributes.normal!==void 0&&(De=2),Y.morphAttributes.color!==void 0&&(De=3);let $e,at,rt,le;if(j){let mt=Bi[j];$e=mt.vertexShader,at=mt.fragmentShader}else $e=P.vertexShader,at=P.fragmentShader,u.update(P),rt=u.getVertexShaderID(P),le=u.getFragmentShaderID(P);let ce=i.getRenderTarget(),be=i.state.buffers.depth.getReversed(),We=H.isInstancedMesh===!0,Ce=H.isBatchedMesh===!0,de=!!P.map,Pe=!!P.matcap,X=!!$,st=!!P.aoMap,He=!!P.lightMap,je=!!P.bumpMap,Be=!!P.normalMap,Ct=!!P.displacementMap,ke=!!P.emissiveMap,ht=!!P.metalnessMap,Vt=!!P.roughnessMap,Rt=P.anisotropy>0,V=P.clearcoat>0,N=P.dispersion>0,re=P.iridescence>0,me=P.sheen>0,ye=P.transmission>0,oe=Rt&&!!P.anisotropyMap,Oe=V&&!!P.clearcoatMap,Ae=V&&!!P.clearcoatNormalMap,qe=V&&!!P.clearcoatRoughnessMap,Ye=re&&!!P.iridescenceMap,Te=re&&!!P.iridescenceThicknessMap,Ue=me&&!!P.sheenColorMap,it=me&&!!P.sheenRoughnessMap,Ze=!!P.specularMap,Fe=!!P.specularColorMap,ct=!!P.specularIntensityMap,Z=ye&&!!P.transmissionMap,Ee=ye&&!!P.thicknessMap,Re=!!P.gradientMap,Ve=!!P.alphaMap,Me=P.alphaTest>0,_e=!!P.alphaHash,ze=!!P.extensions,se=sr;P.toneMapped&&(ce===null||ce.isXRRenderTarget===!0)&&(se=i.toneMapping);let ue={shaderID:j,shaderType:P.type,shaderName:P.name,vertexShader:$e,fragmentShader:at,defines:P.defines,customVertexShaderID:rt,customFragmentShaderID:le,isRawShaderMaterial:P.isRawShaderMaterial===!0,glslVersion:P.glslVersion,precision:g,batching:Ce,batchingColor:Ce&&H._colorsTexture!==null,instancing:We,instancingColor:We&&H.instanceColor!==null,instancingMorph:We&&H.morphTexture!==null,supportsVertexTextures:m,outputColorSpace:ce===null?i.outputColorSpace:ce.isXRRenderTarget===!0?ce.texture.colorSpace:Yr,alphaToCoverage:!!P.alphaToCoverage,map:de,matcap:Pe,envMap:X,envMapMode:X&&$.mapping,envMapCubeUVHeight:G,aoMap:st,lightMap:He,bumpMap:je,normalMap:Be,displacementMap:m&&Ct,emissiveMap:ke,normalMapObjectSpace:Be&&P.normalMapType===Jp,normalMapTangentSpace:Be&&P.normalMapType===Il,metalnessMap:ht,roughnessMap:Vt,anisotropy:Rt,anisotropyMap:oe,clearcoat:V,clearcoatMap:Oe,clearcoatNormalMap:Ae,clearcoatRoughnessMap:qe,dispersion:N,iridescence:re,iridescenceMap:Ye,iridescenceThicknessMap:Te,sheen:me,sheenColorMap:Ue,sheenRoughnessMap:it,specularMap:Ze,specularColorMap:Fe,specularIntensityMap:ct,transmission:ye,transmissionMap:Z,thicknessMap:Ee,gradientMap:Re,opaque:P.transparent===!1&&P.blending===qr&&P.alphaToCoverage===!1,alphaMap:Ve,alphaTest:Me,alphaHash:_e,combine:P.combine,mapUv:de&&b(P.map.channel),aoMapUv:st&&b(P.aoMap.channel),lightMapUv:He&&b(P.lightMap.channel),bumpMapUv:je&&b(P.bumpMap.channel),normalMapUv:Be&&b(P.normalMap.channel),displacementMapUv:Ct&&b(P.displacementMap.channel),emissiveMapUv:ke&&b(P.emissiveMap.channel),metalnessMapUv:ht&&b(P.metalnessMap.channel),roughnessMapUv:Vt&&b(P.roughnessMap.channel),anisotropyMapUv:oe&&b(P.anisotropyMap.channel),clearcoatMapUv:Oe&&b(P.clearcoatMap.channel),clearcoatNormalMapUv:Ae&&b(P.clearcoatNormalMap.channel),clearcoatRoughnessMapUv:qe&&b(P.clearcoatRoughnessMap.channel),iridescenceMapUv:Ye&&b(P.iridescenceMap.channel),iridescenceThicknessMapUv:Te&&b(P.iridescenceThicknessMap.channel),sheenColorMapUv:Ue&&b(P.sheenColorMap.channel),sheenRoughnessMapUv:it&&b(P.sheenRoughnessMap.channel),specularMapUv:Ze&&b(P.specularMap.channel),specularColorMapUv:Fe&&b(P.specularColorMap.channel),specularIntensityMapUv:ct&&b(P.specularIntensityMap.channel),transmissionMapUv:Z&&b(P.transmissionMap.channel),thicknessMapUv:Ee&&b(P.thicknessMap.channel),alphaMapUv:Ve&&b(P.alphaMap.channel),vertexTangents:!!Y.attributes.tangent&&(Be||Rt),vertexColors:P.vertexColors,vertexAlphas:P.vertexColors===!0&&!!Y.attributes.color&&Y.attributes.color.itemSize===4,pointsUvs:H.isPoints===!0&&!!Y.attributes.uv&&(de||Ve),fog:!!W,useFog:P.fog===!0,fogExp2:!!W&&W.isFogExp2,flatShading:P.flatShading===!0&&P.wireframe===!1,sizeAttenuation:P.sizeAttenuation===!0,logarithmicDepthBuffer:f,reversedDepthBuffer:be,skinning:H.isSkinnedMesh===!0,morphTargets:Y.morphAttributes.position!==void 0,morphNormals:Y.morphAttributes.normal!==void 0,morphColors:Y.morphAttributes.color!==void 0,morphTargetsCount:ge,morphTextureStride:De,numDirLights:A.directional.length,numPointLights:A.point.length,numSpotLights:A.spot.length,numSpotLightMaps:A.spotLightMap.length,numRectAreaLights:A.rectArea.length,numHemiLights:A.hemi.length,numDirLightShadows:A.directionalShadowMap.length,numPointLightShadows:A.pointShadowMap.length,numSpotLightShadows:A.spotShadowMap.length,numSpotLightShadowsWithMaps:A.numSpotLightShadowsWithMaps,numLightProbes:A.numLightProbes,numClippingPlanes:c.numPlanes,numClipIntersection:c.numIntersection,dithering:P.dithering,shadowMapEnabled:i.shadowMap.enabled&&B.length>0,shadowMapType:i.shadowMap.type,toneMapping:se,decodeVideoTexture:de&&P.map.isVideoTexture===!0&&wt.getTransfer(P.map.colorSpace)===It,decodeVideoTextureEmissive:ke&&P.emissiveMap.isVideoTexture===!0&&wt.getTransfer(P.emissiveMap.colorSpace)===It,premultipliedAlpha:P.premultipliedAlpha,doubleSided:P.side===wn,flipSided:P.side===cn,useDepthPacking:P.depthPacking>=0,depthPacking:P.depthPacking||0,index0AttributeName:P.index0AttributeName,extensionClipCullDistance:ze&&P.extensions.clipCullDistance===!0&&n.has("WEBGL_clip_cull_distance"),extensionMultiDraw:(ze&&P.extensions.multiDraw===!0||Ce)&&n.has("WEBGL_multi_draw"),rendererExtensionParallelShaderCompile:n.has("KHR_parallel_shader_compile"),customProgramCacheKey:P.customProgramCacheKey()};return ue.vertexUv1s=h.has(1),ue.vertexUv2s=h.has(2),ue.vertexUv3s=h.has(3),h.clear(),ue}function v(P){let A=[];if(P.shaderID?A.push(P.shaderID):(A.push(P.customVertexShaderID),A.push(P.customFragmentShaderID)),P.defines!==void 0)for(let B in P.defines)A.push(B),A.push(P.defines[B]);return P.isRawShaderMaterial===!1&&(T(A,P),w(A,P),A.push(i.outputColorSpace)),A.push(P.customProgramCacheKey),A.join()}function T(P,A){P.push(A.precision),P.push(A.outputColorSpace),P.push(A.envMapMode),P.push(A.envMapCubeUVHeight),P.push(A.mapUv),P.push(A.alphaMapUv),P.push(A.lightMapUv),P.push(A.aoMapUv),P.push(A.bumpMapUv),P.push(A.normalMapUv),P.push(A.displacementMapUv),P.push(A.emissiveMapUv),P.push(A.metalnessMapUv),P.push(A.roughnessMapUv),P.push(A.anisotropyMapUv),P.push(A.clearcoatMapUv),P.push(A.clearcoatNormalMapUv),P.push(A.clearcoatRoughnessMapUv),P.push(A.iridescenceMapUv),P.push(A.iridescenceThicknessMapUv),P.push(A.sheenColorMapUv),P.push(A.sheenRoughnessMapUv),P.push(A.specularMapUv),P.push(A.specularColorMapUv),P.push(A.specularIntensityMapUv),P.push(A.transmissionMapUv),P.push(A.thicknessMapUv),P.push(A.combine),P.push(A.fogExp2),P.push(A.sizeAttenuation),P.push(A.morphTargetsCount),P.push(A.morphAttributeCount),P.push(A.numDirLights),P.push(A.numPointLights),P.push(A.numSpotLights),P.push(A.numSpotLightMaps),P.push(A.numHemiLights),P.push(A.numRectAreaLights),P.push(A.numDirLightShadows),P.push(A.numPointLightShadows),P.push(A.numSpotLightShadows),P.push(A.numSpotLightShadowsWithMaps),P.push(A.numLightProbes),P.push(A.shadowMapType),P.push(A.toneMapping),P.push(A.numClippingPlanes),P.push(A.numClipIntersection),P.push(A.depthPacking)}function w(P,A){l.disableAll(),A.supportsVertexTextures&&l.enable(0),A.instancing&&l.enable(1),A.instancingColor&&l.enable(2),A.instancingMorph&&l.enable(3),A.matcap&&l.enable(4),A.envMap&&l.enable(5),A.normalMapObjectSpace&&l.enable(6),A.normalMapTangentSpace&&l.enable(7),A.clearcoat&&l.enable(8),A.iridescence&&l.enable(9),A.alphaTest&&l.enable(10),A.vertexColors&&l.enable(11),A.vertexAlphas&&l.enable(12),A.vertexUv1s&&l.enable(13),A.vertexUv2s&&l.enable(14),A.vertexUv3s&&l.enable(15),A.vertexTangents&&l.enable(16),A.anisotropy&&l.enable(17),A.alphaHash&&l.enable(18),A.batching&&l.enable(19),A.dispersion&&l.enable(20),A.batchingColor&&l.enable(21),A.gradientMap&&l.enable(22),P.push(l.mask),l.disableAll(),A.fog&&l.enable(0),A.useFog&&l.enable(1),A.flatShading&&l.enable(2),A.logarithmicDepthBuffer&&l.enable(3),A.reversedDepthBuffer&&l.enable(4),A.skinning&&l.enable(5),A.morphTargets&&l.enable(6),A.morphNormals&&l.enable(7),A.morphColors&&l.enable(8),A.premultipliedAlpha&&l.enable(9),A.shadowMapEnabled&&l.enable(10),A.doubleSided&&l.enable(11),A.flipSided&&l.enable(12),A.useDepthPacking&&l.enable(13),A.dithering&&l.enable(14),A.transmission&&l.enable(15),A.sheen&&l.enable(16),A.opaque&&l.enable(17),A.pointsUvs&&l.enable(18),A.decodeVideoTexture&&l.enable(19),A.decodeVideoTextureEmissive&&l.enable(20),A.alphaToCoverage&&l.enable(21),P.push(l.mask)}function M(P){let A=x[P.type],B;if(A){let U=Bi[A];B=am.clone(U.uniforms)}else B=P.uniforms;return B}function R(P,A){let B;for(let U=0,H=p.length;U<H;U++){let W=p[U];if(W.cacheKey===A){B=W,++B.usedTimes;break}}return B===void 0&&(B=new GM(i,A,P,s),p.push(B)),B}function C(P){if(--P.usedTimes===0){let A=p.indexOf(P);p[A]=p[p.length-1],p.pop(),P.destroy()}}function O(P){u.remove(P)}function F(){u.dispose()}return{getParameters:y,getProgramCacheKey:v,getUniforms:M,acquireProgram:R,releaseProgram:C,releaseShaderCache:O,programs:p,dispose:F}}function qM(){let i=new WeakMap;function e(c){return i.has(c)}function t(c){let l=i.get(c);return l===void 0&&(l={},i.set(c,l)),l}function n(c){i.delete(c)}function r(c,l,u){i.get(c)[l]=u}function s(){i=new WeakMap}return{has:e,get:t,remove:n,update:r,dispose:s}}function $M(i,e){return i.groupOrder!==e.groupOrder?i.groupOrder-e.groupOrder:i.renderOrder!==e.renderOrder?i.renderOrder-e.renderOrder:i.material.id!==e.material.id?i.material.id-e.material.id:i.z!==e.z?i.z-e.z:i.id-e.id}function Rm(i,e){return i.groupOrder!==e.groupOrder?i.groupOrder-e.groupOrder:i.renderOrder!==e.renderOrder?i.renderOrder-e.renderOrder:i.z!==e.z?e.z-i.z:i.id-e.id}function Pm(){let i=[],e=0,t=[],n=[],r=[];function s(){e=0,t.length=0,n.length=0,r.length=0}function c(f,m,g,x,b,y){let v=i[e];return v===void 0?(v={id:f.id,object:f,geometry:m,material:g,groupOrder:x,renderOrder:f.renderOrder,z:b,group:y},i[e]=v):(v.id=f.id,v.object=f,v.geometry=m,v.material=g,v.groupOrder=x,v.renderOrder=f.renderOrder,v.z=b,v.group=y),e++,v}function l(f,m,g,x,b,y){let v=c(f,m,g,x,b,y);g.transmission>0?n.push(v):g.transparent===!0?r.push(v):t.push(v)}function u(f,m,g,x,b,y){let v=c(f,m,g,x,b,y);g.transmission>0?n.unshift(v):g.transparent===!0?r.unshift(v):t.unshift(v)}function h(f,m){t.length>1&&t.sort(f||$M),n.length>1&&n.sort(m||Rm),r.length>1&&r.sort(m||Rm)}function p(){for(let f=e,m=i.length;f<m;f++){let g=i[f];if(g.id===null)break;g.id=null,g.object=null,g.geometry=null,g.material=null,g.group=null}}return{opaque:t,transmissive:n,transparent:r,init:s,push:l,unshift:u,finish:p,sort:h}}function YM(){let i=new WeakMap;function e(n,r){let s=i.get(n),c;return s===void 0?(c=new Pm,i.set(n,[c])):r>=s.length?(c=new Pm,s.push(c)):c=s[r],c}function t(){i=new WeakMap}return{get:e,dispose:t}}function ZM(){let i={};return{get:function(e){if(i[e.id]!==void 0)return i[e.id];let t;switch(e.type){case"DirectionalLight":t={direction:new K,color:new Je};break;case"SpotLight":t={position:new K,direction:new K,color:new Je,distance:0,coneCos:0,penumbraCos:0,decay:0};break;case"PointLight":t={position:new K,color:new Je,distance:0,decay:0};break;case"HemisphereLight":t={direction:new K,skyColor:new Je,groundColor:new Je};break;case"RectAreaLight":t={color:new Je,position:new K,halfWidth:new K,halfHeight:new K};break}return i[e.id]=t,t}}}function JM(){let i={};return{get:function(e){if(i[e.id]!==void 0)return i[e.id];let t;switch(e.type){case"DirectionalLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new dt};break;case"SpotLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new dt};break;case"PointLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new dt,shadowCameraNear:1,shadowCameraFar:1e3};break}return i[e.id]=t,t}}}var jM=0;function KM(i,e){return(e.castShadow?2:0)-(i.castShadow?2:0)+(e.map?1:0)-(i.map?1:0)}function QM(i){let e=new ZM,t=JM(),n={version:0,hash:{directionalLength:-1,pointLength:-1,spotLength:-1,rectAreaLength:-1,hemiLength:-1,numDirectionalShadows:-1,numPointShadows:-1,numSpotShadows:-1,numSpotMaps:-1,numLightProbes:-1},ambient:[0,0,0],probe:[],directional:[],directionalShadow:[],directionalShadowMap:[],directionalShadowMatrix:[],spot:[],spotLightMap:[],spotShadow:[],spotShadowMap:[],spotLightMatrix:[],rectArea:[],rectAreaLTC1:null,rectAreaLTC2:null,point:[],pointShadow:[],pointShadowMap:[],pointShadowMatrix:[],hemi:[],numSpotLightShadowsWithMaps:0,numLightProbes:0};for(let h=0;h<9;h++)n.probe.push(new K);let r=new K,s=new Dt,c=new Dt;function l(h){let p=0,f=0,m=0;for(let P=0;P<9;P++)n.probe[P].set(0,0,0);let g=0,x=0,b=0,y=0,v=0,T=0,w=0,M=0,R=0,C=0,O=0;h.sort(KM);for(let P=0,A=h.length;P<A;P++){let B=h[P],U=B.color,H=B.intensity,W=B.distance,Y=B.shadow&&B.shadow.map?B.shadow.map.texture:null;if(B.isAmbientLight)p+=U.r*H,f+=U.g*H,m+=U.b*H;else if(B.isLightProbe){for(let q=0;q<9;q++)n.probe[q].addScaledVector(B.sh.coefficients[q],H);O++}else if(B.isDirectionalLight){let q=e.get(B);if(q.color.copy(B.color).multiplyScalar(B.intensity),B.castShadow){let $=B.shadow,G=t.get(B);G.shadowIntensity=$.intensity,G.shadowBias=$.bias,G.shadowNormalBias=$.normalBias,G.shadowRadius=$.radius,G.shadowMapSize=$.mapSize,n.directionalShadow[g]=G,n.directionalShadowMap[g]=Y,n.directionalShadowMatrix[g]=B.shadow.matrix,T++}n.directional[g]=q,g++}else if(B.isSpotLight){let q=e.get(B);q.position.setFromMatrixPosition(B.matrixWorld),q.color.copy(U).multiplyScalar(H),q.distance=W,q.coneCos=Math.cos(B.angle),q.penumbraCos=Math.cos(B.angle*(1-B.penumbra)),q.decay=B.decay,n.spot[b]=q;let $=B.shadow;if(B.map&&(n.spotLightMap[R]=B.map,R++,$.updateMatrices(B),B.castShadow&&C++),n.spotLightMatrix[b]=$.matrix,B.castShadow){let G=t.get(B);G.shadowIntensity=$.intensity,G.shadowBias=$.bias,G.shadowNormalBias=$.normalBias,G.shadowRadius=$.radius,G.shadowMapSize=$.mapSize,n.spotShadow[b]=G,n.spotShadowMap[b]=Y,M++}b++}else if(B.isRectAreaLight){let q=e.get(B);q.color.copy(U).multiplyScalar(H),q.halfWidth.set(B.width*.5,0,0),q.halfHeight.set(0,B.height*.5,0),n.rectArea[y]=q,y++}else if(B.isPointLight){let q=e.get(B);if(q.color.copy(B.color).multiplyScalar(B.intensity),q.distance=B.distance,q.decay=B.decay,B.castShadow){let $=B.shadow,G=t.get(B);G.shadowIntensity=$.intensity,G.shadowBias=$.bias,G.shadowNormalBias=$.normalBias,G.shadowRadius=$.radius,G.shadowMapSize=$.mapSize,G.shadowCameraNear=$.camera.near,G.shadowCameraFar=$.camera.far,n.pointShadow[x]=G,n.pointShadowMap[x]=Y,n.pointShadowMatrix[x]=B.shadow.matrix,w++}n.point[x]=q,x++}else if(B.isHemisphereLight){let q=e.get(B);q.skyColor.copy(B.color).multiplyScalar(H),q.groundColor.copy(B.groundColor).multiplyScalar(H),n.hemi[v]=q,v++}}y>0&&(i.has("OES_texture_float_linear")===!0?(n.rectAreaLTC1=Le.LTC_FLOAT_1,n.rectAreaLTC2=Le.LTC_FLOAT_2):(n.rectAreaLTC1=Le.LTC_HALF_1,n.rectAreaLTC2=Le.LTC_HALF_2)),n.ambient[0]=p,n.ambient[1]=f,n.ambient[2]=m;let F=n.hash;(F.directionalLength!==g||F.pointLength!==x||F.spotLength!==b||F.rectAreaLength!==y||F.hemiLength!==v||F.numDirectionalShadows!==T||F.numPointShadows!==w||F.numSpotShadows!==M||F.numSpotMaps!==R||F.numLightProbes!==O)&&(n.directional.length=g,n.spot.length=b,n.rectArea.length=y,n.point.length=x,n.hemi.length=v,n.directionalShadow.length=T,n.directionalShadowMap.length=T,n.pointShadow.length=w,n.pointShadowMap.length=w,n.spotShadow.length=M,n.spotShadowMap.length=M,n.directionalShadowMatrix.length=T,n.pointShadowMatrix.length=w,n.spotLightMatrix.length=M+R-C,n.spotLightMap.length=R,n.numSpotLightShadowsWithMaps=C,n.numLightProbes=O,F.directionalLength=g,F.pointLength=x,F.spotLength=b,F.rectAreaLength=y,F.hemiLength=v,F.numDirectionalShadows=T,F.numPointShadows=w,F.numSpotShadows=M,F.numSpotMaps=R,F.numLightProbes=O,n.version=jM++)}function u(h,p){let f=0,m=0,g=0,x=0,b=0,y=p.matrixWorldInverse;for(let v=0,T=h.length;v<T;v++){let w=h[v];if(w.isDirectionalLight){let M=n.directional[f];M.direction.setFromMatrixPosition(w.matrixWorld),r.setFromMatrixPosition(w.target.matrixWorld),M.direction.sub(r),M.direction.transformDirection(y),f++}else if(w.isSpotLight){let M=n.spot[g];M.position.setFromMatrixPosition(w.matrixWorld),M.position.applyMatrix4(y),M.direction.setFromMatrixPosition(w.matrixWorld),r.setFromMatrixPosition(w.target.matrixWorld),M.direction.sub(r),M.direction.transformDirection(y),g++}else if(w.isRectAreaLight){let M=n.rectArea[x];M.position.setFromMatrixPosition(w.matrixWorld),M.position.applyMatrix4(y),c.identity(),s.copy(w.matrixWorld),s.premultiply(y),c.extractRotation(s),M.halfWidth.set(w.width*.5,0,0),M.halfHeight.set(0,w.height*.5,0),M.halfWidth.applyMatrix4(c),M.halfHeight.applyMatrix4(c),x++}else if(w.isPointLight){let M=n.point[m];M.position.setFromMatrixPosition(w.matrixWorld),M.position.applyMatrix4(y),m++}else if(w.isHemisphereLight){let M=n.hemi[b];M.direction.setFromMatrixPosition(w.matrixWorld),M.direction.transformDirection(y),b++}}}return{setup:l,setupView:u,state:n}}function Im(i){let e=new QM(i),t=[],n=[];function r(p){h.camera=p,t.length=0,n.length=0}function s(p){t.push(p)}function c(p){n.push(p)}function l(){e.setup(t)}function u(p){e.setupView(t,p)}let h={lightsArray:t,shadowsArray:n,camera:null,lights:e,transmissionRenderTarget:{}};return{init:r,state:h,setupLights:l,setupLightsView:u,pushLight:s,pushShadow:c}}function ew(i){let e=new WeakMap;function t(r,s=0){let c=e.get(r),l;return c===void 0?(l=new Im(i),e.set(r,[l])):s>=c.length?(l=new Im(i),c.push(l)):l=c[s],l}function n(){e=new WeakMap}return{get:t,dispose:n}}var tw=`void main() {
	gl_Position = vec4( position, 1.0 );
}`,nw=`uniform sampler2D shadow_pass;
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
}`;function iw(i,e,t){let n=new Hs,r=new dt,s=new dt,c=new Pt,l=new Tc({depthPacking:Zp}),u=new Ac,h={},p=t.maxTextureSize,f={[hi]:cn,[cn]:hi,[wn]:wn},m=new fi({defines:{VSM_SAMPLES:8},uniforms:{shadow_pass:{value:null},resolution:{value:new dt},radius:{value:4}},vertexShader:tw,fragmentShader:nw}),g=m.clone();g.defines.HORIZONTAL_PASS=1;let x=new zt;x.setAttribute("position",new An(new Float32Array([-1,-1,.5,3,-1,.5,-1,3,.5]),3));let b=new kt(x,m),y=this;this.enabled=!1,this.autoUpdate=!0,this.needsUpdate=!1,this.type=Su;let v=this.type;this.render=function(C,O,F){if(y.enabled===!1||y.autoUpdate===!1&&y.needsUpdate===!1||C.length===0)return;let P=i.getRenderTarget(),A=i.getActiveCubeFace(),B=i.getActiveMipmapLevel(),U=i.state;U.setBlending(rr),U.buffers.depth.getReversed()===!0?U.buffers.color.setClear(0,0,0,0):U.buffers.color.setClear(1,1,1,1),U.buffers.depth.setTest(!0),U.setScissorTest(!1);let H=v!==Oi&&this.type===Oi,W=v===Oi&&this.type!==Oi;for(let Y=0,q=C.length;Y<q;Y++){let $=C[Y],G=$.shadow;if(G===void 0){console.warn("THREE.WebGLShadowMap:",$,"has no shadow.");continue}if(G.autoUpdate===!1&&G.needsUpdate===!1)continue;r.copy(G.mapSize);let j=G.getFrameExtents();if(r.multiply(j),s.copy(G.mapSize),(r.x>p||r.y>p)&&(r.x>p&&(s.x=Math.floor(p/j.x),r.x=s.x*j.x,G.mapSize.x=s.x),r.y>p&&(s.y=Math.floor(p/j.y),r.y=s.y*j.y,G.mapSize.y=s.y)),G.map===null||H===!0||W===!0){let ge=this.type!==Oi?{minFilter:Cn,magFilter:Cn}:{};G.map!==null&&G.map.dispose(),G.map=new Li(r.x,r.y,ge),G.map.texture.name=$.name+".shadowMap",G.camera.updateProjectionMatrix()}i.setRenderTarget(G.map),i.clear();let ie=G.getViewportCount();for(let ge=0;ge<ie;ge++){let De=G.getViewport(ge);c.set(s.x*De.x,s.y*De.y,s.x*De.z,s.y*De.w),U.viewport(c),G.updateMatrices($,ge),n=G.getFrustum(),M(O,F,G.camera,$,this.type)}G.isPointLightShadow!==!0&&this.type===Oi&&T(G,F),G.needsUpdate=!1}v=this.type,y.needsUpdate=!1,i.setRenderTarget(P,A,B)};function T(C,O){let F=e.update(b);m.defines.VSM_SAMPLES!==C.blurSamples&&(m.defines.VSM_SAMPLES=C.blurSamples,g.defines.VSM_SAMPLES=C.blurSamples,m.needsUpdate=!0,g.needsUpdate=!0),C.mapPass===null&&(C.mapPass=new Li(r.x,r.y)),m.uniforms.shadow_pass.value=C.map.texture,m.uniforms.resolution.value=C.mapSize,m.uniforms.radius.value=C.radius,i.setRenderTarget(C.mapPass),i.clear(),i.renderBufferDirect(O,null,F,m,b,null),g.uniforms.shadow_pass.value=C.mapPass.texture,g.uniforms.resolution.value=C.mapSize,g.uniforms.radius.value=C.radius,i.setRenderTarget(C.map),i.clear(),i.renderBufferDirect(O,null,F,g,b,null)}function w(C,O,F,P){let A=null,B=F.isPointLight===!0?C.customDistanceMaterial:C.customDepthMaterial;if(B!==void 0)A=B;else if(A=F.isPointLight===!0?u:l,i.localClippingEnabled&&O.clipShadows===!0&&Array.isArray(O.clippingPlanes)&&O.clippingPlanes.length!==0||O.displacementMap&&O.displacementScale!==0||O.alphaMap&&O.alphaTest>0||O.map&&O.alphaTest>0||O.alphaToCoverage===!0){let U=A.uuid,H=O.uuid,W=h[U];W===void 0&&(W={},h[U]=W);let Y=W[H];Y===void 0&&(Y=A.clone(),W[H]=Y,O.addEventListener("dispose",R)),A=Y}if(A.visible=O.visible,A.wireframe=O.wireframe,P===Oi?A.side=O.shadowSide!==null?O.shadowSide:O.side:A.side=O.shadowSide!==null?O.shadowSide:f[O.side],A.alphaMap=O.alphaMap,A.alphaTest=O.alphaToCoverage===!0?.5:O.alphaTest,A.map=O.map,A.clipShadows=O.clipShadows,A.clippingPlanes=O.clippingPlanes,A.clipIntersection=O.clipIntersection,A.displacementMap=O.displacementMap,A.displacementScale=O.displacementScale,A.displacementBias=O.displacementBias,A.wireframeLinewidth=O.wireframeLinewidth,A.linewidth=O.linewidth,F.isPointLight===!0&&A.isMeshDistanceMaterial===!0){let U=i.properties.get(A);U.light=F}return A}function M(C,O,F,P,A){if(C.visible===!1)return;if(C.layers.test(O.layers)&&(C.isMesh||C.isLine||C.isPoints)&&(C.castShadow||C.receiveShadow&&A===Oi)&&(!C.frustumCulled||n.intersectsObject(C))){C.modelViewMatrix.multiplyMatrices(F.matrixWorldInverse,C.matrixWorld);let H=e.update(C),W=C.material;if(Array.isArray(W)){let Y=H.groups;for(let q=0,$=Y.length;q<$;q++){let G=Y[q],j=W[G.materialIndex];if(j&&j.visible){let ie=w(C,j,P,A);C.onBeforeShadow(i,C,O,F,H,ie,G),i.renderBufferDirect(F,null,H,ie,C,G),C.onAfterShadow(i,C,O,F,H,ie,G)}}}else if(W.visible){let Y=w(C,W,P,A);C.onBeforeShadow(i,C,O,F,H,Y,null),i.renderBufferDirect(F,null,H,Y,C,null),C.onAfterShadow(i,C,O,F,H,Y,null)}}let U=C.children;for(let H=0,W=U.length;H<W;H++)M(U[H],O,F,P,A)}function R(C){C.target.removeEventListener("dispose",R);for(let F in h){let P=h[F],A=C.target.uuid;A in P&&(P[A].dispose(),delete P[A])}}}var rw={[Bc]:zc,[Vc]:Wc,[Hc]:Xc,[$r]:Gc,[zc]:Bc,[Wc]:Vc,[Xc]:Hc,[Gc]:$r};function sw(i,e){function t(){let Z=!1,Ee=new Pt,Re=null,Ve=new Pt(0,0,0,0);return{setMask:function(Me){Re!==Me&&!Z&&(i.colorMask(Me,Me,Me,Me),Re=Me)},setLocked:function(Me){Z=Me},setClear:function(Me,_e,ze,se,ue){ue===!0&&(Me*=se,_e*=se,ze*=se),Ee.set(Me,_e,ze,se),Ve.equals(Ee)===!1&&(i.clearColor(Me,_e,ze,se),Ve.copy(Ee))},reset:function(){Z=!1,Re=null,Ve.set(-1,0,0,0)}}}function n(){let Z=!1,Ee=!1,Re=null,Ve=null,Me=null;return{setReversed:function(_e){if(Ee!==_e){let ze=e.get("EXT_clip_control");_e?ze.clipControlEXT(ze.LOWER_LEFT_EXT,ze.ZERO_TO_ONE_EXT):ze.clipControlEXT(ze.LOWER_LEFT_EXT,ze.NEGATIVE_ONE_TO_ONE_EXT),Ee=_e;let se=Me;Me=null,this.setClear(se)}},getReversed:function(){return Ee},setTest:function(_e){_e?ce(i.DEPTH_TEST):be(i.DEPTH_TEST)},setMask:function(_e){Re!==_e&&!Z&&(i.depthMask(_e),Re=_e)},setFunc:function(_e){if(Ee&&(_e=rw[_e]),Ve!==_e){switch(_e){case Bc:i.depthFunc(i.NEVER);break;case zc:i.depthFunc(i.ALWAYS);break;case Vc:i.depthFunc(i.LESS);break;case $r:i.depthFunc(i.LEQUAL);break;case Hc:i.depthFunc(i.EQUAL);break;case Gc:i.depthFunc(i.GEQUAL);break;case Wc:i.depthFunc(i.GREATER);break;case Xc:i.depthFunc(i.NOTEQUAL);break;default:i.depthFunc(i.LEQUAL)}Ve=_e}},setLocked:function(_e){Z=_e},setClear:function(_e){Me!==_e&&(Ee&&(_e=1-_e),i.clearDepth(_e),Me=_e)},reset:function(){Z=!1,Re=null,Ve=null,Me=null,Ee=!1}}}function r(){let Z=!1,Ee=null,Re=null,Ve=null,Me=null,_e=null,ze=null,se=null,ue=null;return{setTest:function(mt){Z||(mt?ce(i.STENCIL_TEST):be(i.STENCIL_TEST))},setMask:function(mt){Ee!==mt&&!Z&&(i.stencilMask(mt),Ee=mt)},setFunc:function(mt,Vn,Qt){(Re!==mt||Ve!==Vn||Me!==Qt)&&(i.stencilFunc(mt,Vn,Qt),Re=mt,Ve=Vn,Me=Qt)},setOp:function(mt,Vn,Qt){(_e!==mt||ze!==Vn||se!==Qt)&&(i.stencilOp(mt,Vn,Qt),_e=mt,ze=Vn,se=Qt)},setLocked:function(mt){Z=mt},setClear:function(mt){ue!==mt&&(i.clearStencil(mt),ue=mt)},reset:function(){Z=!1,Ee=null,Re=null,Ve=null,Me=null,_e=null,ze=null,se=null,ue=null}}}let s=new t,c=new n,l=new r,u=new WeakMap,h=new WeakMap,p={},f={},m=new WeakMap,g=[],x=null,b=!1,y=null,v=null,T=null,w=null,M=null,R=null,C=null,O=new Je(0,0,0),F=0,P=!1,A=null,B=null,U=null,H=null,W=null,Y=i.getParameter(i.MAX_COMBINED_TEXTURE_IMAGE_UNITS),q=!1,$=0,G=i.getParameter(i.VERSION);G.indexOf("WebGL")!==-1?($=parseFloat(/^WebGL (\d)/.exec(G)[1]),q=$>=1):G.indexOf("OpenGL ES")!==-1&&($=parseFloat(/^OpenGL ES (\d)/.exec(G)[1]),q=$>=2);let j=null,ie={},ge=i.getParameter(i.SCISSOR_BOX),De=i.getParameter(i.VIEWPORT),$e=new Pt().fromArray(ge),at=new Pt().fromArray(De);function rt(Z,Ee,Re,Ve){let Me=new Uint8Array(4),_e=i.createTexture();i.bindTexture(Z,_e),i.texParameteri(Z,i.TEXTURE_MIN_FILTER,i.NEAREST),i.texParameteri(Z,i.TEXTURE_MAG_FILTER,i.NEAREST);for(let ze=0;ze<Re;ze++)Z===i.TEXTURE_3D||Z===i.TEXTURE_2D_ARRAY?i.texImage3D(Ee,0,i.RGBA,1,1,Ve,0,i.RGBA,i.UNSIGNED_BYTE,Me):i.texImage2D(Ee+ze,0,i.RGBA,1,1,0,i.RGBA,i.UNSIGNED_BYTE,Me);return _e}let le={};le[i.TEXTURE_2D]=rt(i.TEXTURE_2D,i.TEXTURE_2D,1),le[i.TEXTURE_CUBE_MAP]=rt(i.TEXTURE_CUBE_MAP,i.TEXTURE_CUBE_MAP_POSITIVE_X,6),le[i.TEXTURE_2D_ARRAY]=rt(i.TEXTURE_2D_ARRAY,i.TEXTURE_2D_ARRAY,1,1),le[i.TEXTURE_3D]=rt(i.TEXTURE_3D,i.TEXTURE_3D,1,1),s.setClear(0,0,0,1),c.setClear(1),l.setClear(0),ce(i.DEPTH_TEST),c.setFunc($r),je(!1),Be(xu),ce(i.CULL_FACE),st(rr);function ce(Z){p[Z]!==!0&&(i.enable(Z),p[Z]=!0)}function be(Z){p[Z]!==!1&&(i.disable(Z),p[Z]=!1)}function We(Z,Ee){return f[Z]!==Ee?(i.bindFramebuffer(Z,Ee),f[Z]=Ee,Z===i.DRAW_FRAMEBUFFER&&(f[i.FRAMEBUFFER]=Ee),Z===i.FRAMEBUFFER&&(f[i.DRAW_FRAMEBUFFER]=Ee),!0):!1}function Ce(Z,Ee){let Re=g,Ve=!1;if(Z){Re=m.get(Ee),Re===void 0&&(Re=[],m.set(Ee,Re));let Me=Z.textures;if(Re.length!==Me.length||Re[0]!==i.COLOR_ATTACHMENT0){for(let _e=0,ze=Me.length;_e<ze;_e++)Re[_e]=i.COLOR_ATTACHMENT0+_e;Re.length=Me.length,Ve=!0}}else Re[0]!==i.BACK&&(Re[0]=i.BACK,Ve=!0);Ve&&i.drawBuffers(Re)}function de(Z){return x!==Z?(i.useProgram(Z),x=Z,!0):!1}let Pe={[Sr]:i.FUNC_ADD,[Sp]:i.FUNC_SUBTRACT,[bp]:i.FUNC_REVERSE_SUBTRACT};Pe[Mp]=i.MIN,Pe[wp]=i.MAX;let X={[Ep]:i.ZERO,[Tp]:i.ONE,[Ap]:i.SRC_COLOR,[mc]:i.SRC_ALPHA,[Fp]:i.SRC_ALPHA_SATURATE,[Ip]:i.DST_COLOR,[Rp]:i.DST_ALPHA,[Cp]:i.ONE_MINUS_SRC_COLOR,[gc]:i.ONE_MINUS_SRC_ALPHA,[Dp]:i.ONE_MINUS_DST_COLOR,[Pp]:i.ONE_MINUS_DST_ALPHA,[Lp]:i.CONSTANT_COLOR,[Up]:i.ONE_MINUS_CONSTANT_COLOR,[Np]:i.CONSTANT_ALPHA,[Op]:i.ONE_MINUS_CONSTANT_ALPHA};function st(Z,Ee,Re,Ve,Me,_e,ze,se,ue,mt){if(Z===rr){b===!0&&(be(i.BLEND),b=!1);return}if(b===!1&&(ce(i.BLEND),b=!0),Z!==xp){if(Z!==y||mt!==P){if((v!==Sr||M!==Sr)&&(i.blendEquation(i.FUNC_ADD),v=Sr,M=Sr),mt)switch(Z){case qr:i.blendFuncSeparate(i.ONE,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case bu:i.blendFunc(i.ONE,i.ONE);break;case Mu:i.blendFuncSeparate(i.ZERO,i.ONE_MINUS_SRC_COLOR,i.ZERO,i.ONE);break;case wu:i.blendFuncSeparate(i.DST_COLOR,i.ONE_MINUS_SRC_ALPHA,i.ZERO,i.ONE);break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}else switch(Z){case qr:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case bu:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE,i.ONE,i.ONE);break;case Mu:console.error("THREE.WebGLState: SubtractiveBlending requires material.premultipliedAlpha = true");break;case wu:console.error("THREE.WebGLState: MultiplyBlending requires material.premultipliedAlpha = true");break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}T=null,w=null,R=null,C=null,O.set(0,0,0),F=0,y=Z,P=mt}return}Me=Me||Ee,_e=_e||Re,ze=ze||Ve,(Ee!==v||Me!==M)&&(i.blendEquationSeparate(Pe[Ee],Pe[Me]),v=Ee,M=Me),(Re!==T||Ve!==w||_e!==R||ze!==C)&&(i.blendFuncSeparate(X[Re],X[Ve],X[_e],X[ze]),T=Re,w=Ve,R=_e,C=ze),(se.equals(O)===!1||ue!==F)&&(i.blendColor(se.r,se.g,se.b,ue),O.copy(se),F=ue),y=Z,P=!1}function He(Z,Ee){Z.side===wn?be(i.CULL_FACE):ce(i.CULL_FACE);let Re=Z.side===cn;Ee&&(Re=!Re),je(Re),Z.blending===qr&&Z.transparent===!1?st(rr):st(Z.blending,Z.blendEquation,Z.blendSrc,Z.blendDst,Z.blendEquationAlpha,Z.blendSrcAlpha,Z.blendDstAlpha,Z.blendColor,Z.blendAlpha,Z.premultipliedAlpha),c.setFunc(Z.depthFunc),c.setTest(Z.depthTest),c.setMask(Z.depthWrite),s.setMask(Z.colorWrite);let Ve=Z.stencilWrite;l.setTest(Ve),Ve&&(l.setMask(Z.stencilWriteMask),l.setFunc(Z.stencilFunc,Z.stencilRef,Z.stencilFuncMask),l.setOp(Z.stencilFail,Z.stencilZFail,Z.stencilZPass)),ke(Z.polygonOffset,Z.polygonOffsetFactor,Z.polygonOffsetUnits),Z.alphaToCoverage===!0?ce(i.SAMPLE_ALPHA_TO_COVERAGE):be(i.SAMPLE_ALPHA_TO_COVERAGE)}function je(Z){A!==Z&&(Z?i.frontFace(i.CW):i.frontFace(i.CCW),A=Z)}function Be(Z){Z!==_p?(ce(i.CULL_FACE),Z!==B&&(Z===xu?i.cullFace(i.BACK):Z===vp?i.cullFace(i.FRONT):i.cullFace(i.FRONT_AND_BACK))):be(i.CULL_FACE),B=Z}function Ct(Z){Z!==U&&(q&&i.lineWidth(Z),U=Z)}function ke(Z,Ee,Re){Z?(ce(i.POLYGON_OFFSET_FILL),(H!==Ee||W!==Re)&&(i.polygonOffset(Ee,Re),H=Ee,W=Re)):be(i.POLYGON_OFFSET_FILL)}function ht(Z){Z?ce(i.SCISSOR_TEST):be(i.SCISSOR_TEST)}function Vt(Z){Z===void 0&&(Z=i.TEXTURE0+Y-1),j!==Z&&(i.activeTexture(Z),j=Z)}function Rt(Z,Ee,Re){Re===void 0&&(j===null?Re=i.TEXTURE0+Y-1:Re=j);let Ve=ie[Re];Ve===void 0&&(Ve={type:void 0,texture:void 0},ie[Re]=Ve),(Ve.type!==Z||Ve.texture!==Ee)&&(j!==Re&&(i.activeTexture(Re),j=Re),i.bindTexture(Z,Ee||le[Z]),Ve.type=Z,Ve.texture=Ee)}function V(){let Z=ie[j];Z!==void 0&&Z.type!==void 0&&(i.bindTexture(Z.type,null),Z.type=void 0,Z.texture=void 0)}function N(){try{i.compressedTexImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function re(){try{i.compressedTexImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function me(){try{i.texSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function ye(){try{i.texSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function oe(){try{i.compressedTexSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Oe(){try{i.compressedTexSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Ae(){try{i.texStorage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function qe(){try{i.texStorage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Ye(){try{i.texImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Te(){try{i.texImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Ue(Z){$e.equals(Z)===!1&&(i.scissor(Z.x,Z.y,Z.z,Z.w),$e.copy(Z))}function it(Z){at.equals(Z)===!1&&(i.viewport(Z.x,Z.y,Z.z,Z.w),at.copy(Z))}function Ze(Z,Ee){let Re=h.get(Ee);Re===void 0&&(Re=new WeakMap,h.set(Ee,Re));let Ve=Re.get(Z);Ve===void 0&&(Ve=i.getUniformBlockIndex(Ee,Z.name),Re.set(Z,Ve))}function Fe(Z,Ee){let Ve=h.get(Ee).get(Z);u.get(Ee)!==Ve&&(i.uniformBlockBinding(Ee,Ve,Z.__bindingPointIndex),u.set(Ee,Ve))}function ct(){i.disable(i.BLEND),i.disable(i.CULL_FACE),i.disable(i.DEPTH_TEST),i.disable(i.POLYGON_OFFSET_FILL),i.disable(i.SCISSOR_TEST),i.disable(i.STENCIL_TEST),i.disable(i.SAMPLE_ALPHA_TO_COVERAGE),i.blendEquation(i.FUNC_ADD),i.blendFunc(i.ONE,i.ZERO),i.blendFuncSeparate(i.ONE,i.ZERO,i.ONE,i.ZERO),i.blendColor(0,0,0,0),i.colorMask(!0,!0,!0,!0),i.clearColor(0,0,0,0),i.depthMask(!0),i.depthFunc(i.LESS),c.setReversed(!1),i.clearDepth(1),i.stencilMask(4294967295),i.stencilFunc(i.ALWAYS,0,4294967295),i.stencilOp(i.KEEP,i.KEEP,i.KEEP),i.clearStencil(0),i.cullFace(i.BACK),i.frontFace(i.CCW),i.polygonOffset(0,0),i.activeTexture(i.TEXTURE0),i.bindFramebuffer(i.FRAMEBUFFER,null),i.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),i.bindFramebuffer(i.READ_FRAMEBUFFER,null),i.useProgram(null),i.lineWidth(1),i.scissor(0,0,i.canvas.width,i.canvas.height),i.viewport(0,0,i.canvas.width,i.canvas.height),p={},j=null,ie={},f={},m=new WeakMap,g=[],x=null,b=!1,y=null,v=null,T=null,w=null,M=null,R=null,C=null,O=new Je(0,0,0),F=0,P=!1,A=null,B=null,U=null,H=null,W=null,$e.set(0,0,i.canvas.width,i.canvas.height),at.set(0,0,i.canvas.width,i.canvas.height),s.reset(),c.reset(),l.reset()}return{buffers:{color:s,depth:c,stencil:l},enable:ce,disable:be,bindFramebuffer:We,drawBuffers:Ce,useProgram:de,setBlending:st,setMaterial:He,setFlipSided:je,setCullFace:Be,setLineWidth:Ct,setPolygonOffset:ke,setScissorTest:ht,activeTexture:Vt,bindTexture:Rt,unbindTexture:V,compressedTexImage2D:N,compressedTexImage3D:re,texImage2D:Ye,texImage3D:Te,updateUBOMapping:Ze,uniformBlockBinding:Fe,texStorage2D:Ae,texStorage3D:qe,texSubImage2D:me,texSubImage3D:ye,compressedTexSubImage2D:oe,compressedTexSubImage3D:Oe,scissor:Ue,viewport:it,reset:ct}}function ow(i,e,t,n,r,s,c){let l=e.has("WEBGL_multisampled_render_to_texture")?e.get("WEBGL_multisampled_render_to_texture"):null,u=typeof navigator>"u"?!1:/OculusBrowser/g.test(navigator.userAgent),h=new dt,p=new WeakMap,f,m=new WeakMap,g=!1;try{g=typeof OffscreenCanvas<"u"&&new OffscreenCanvas(1,1).getContext("2d")!==null}catch{}function x(V,N){return g?new OffscreenCanvas(V,N):Fo("canvas")}function b(V,N,re){let me=1,ye=Rt(V);if((ye.width>re||ye.height>re)&&(me=re/Math.max(ye.width,ye.height)),me<1)if(typeof HTMLImageElement<"u"&&V instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&V instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&V instanceof ImageBitmap||typeof VideoFrame<"u"&&V instanceof VideoFrame){let oe=Math.floor(me*ye.width),Oe=Math.floor(me*ye.height);f===void 0&&(f=x(oe,Oe));let Ae=N?x(oe,Oe):f;return Ae.width=oe,Ae.height=Oe,Ae.getContext("2d").drawImage(V,0,0,oe,Oe),console.warn("THREE.WebGLRenderer: Texture has been resized from ("+ye.width+"x"+ye.height+") to ("+oe+"x"+Oe+")."),Ae}else return"data"in V&&console.warn("THREE.WebGLRenderer: Image in DataTexture is too big ("+ye.width+"x"+ye.height+")."),V;return V}function y(V){return V.generateMipmaps}function v(V){i.generateMipmap(V)}function T(V){return V.isWebGLCubeRenderTarget?i.TEXTURE_CUBE_MAP:V.isWebGL3DRenderTarget?i.TEXTURE_3D:V.isWebGLArrayRenderTarget||V.isCompressedArrayTexture?i.TEXTURE_2D_ARRAY:i.TEXTURE_2D}function w(V,N,re,me,ye=!1){if(V!==null){if(i[V]!==void 0)return i[V];console.warn("THREE.WebGLRenderer: Attempt to use non-existing WebGL internal format '"+V+"'")}let oe=N;if(N===i.RED&&(re===i.FLOAT&&(oe=i.R32F),re===i.HALF_FLOAT&&(oe=i.R16F),re===i.UNSIGNED_BYTE&&(oe=i.R8)),N===i.RED_INTEGER&&(re===i.UNSIGNED_BYTE&&(oe=i.R8UI),re===i.UNSIGNED_SHORT&&(oe=i.R16UI),re===i.UNSIGNED_INT&&(oe=i.R32UI),re===i.BYTE&&(oe=i.R8I),re===i.SHORT&&(oe=i.R16I),re===i.INT&&(oe=i.R32I)),N===i.RG&&(re===i.FLOAT&&(oe=i.RG32F),re===i.HALF_FLOAT&&(oe=i.RG16F),re===i.UNSIGNED_BYTE&&(oe=i.RG8)),N===i.RG_INTEGER&&(re===i.UNSIGNED_BYTE&&(oe=i.RG8UI),re===i.UNSIGNED_SHORT&&(oe=i.RG16UI),re===i.UNSIGNED_INT&&(oe=i.RG32UI),re===i.BYTE&&(oe=i.RG8I),re===i.SHORT&&(oe=i.RG16I),re===i.INT&&(oe=i.RG32I)),N===i.RGB_INTEGER&&(re===i.UNSIGNED_BYTE&&(oe=i.RGB8UI),re===i.UNSIGNED_SHORT&&(oe=i.RGB16UI),re===i.UNSIGNED_INT&&(oe=i.RGB32UI),re===i.BYTE&&(oe=i.RGB8I),re===i.SHORT&&(oe=i.RGB16I),re===i.INT&&(oe=i.RGB32I)),N===i.RGBA_INTEGER&&(re===i.UNSIGNED_BYTE&&(oe=i.RGBA8UI),re===i.UNSIGNED_SHORT&&(oe=i.RGBA16UI),re===i.UNSIGNED_INT&&(oe=i.RGBA32UI),re===i.BYTE&&(oe=i.RGBA8I),re===i.SHORT&&(oe=i.RGBA16I),re===i.INT&&(oe=i.RGBA32I)),N===i.RGB&&(re===i.UNSIGNED_INT_5_9_9_9_REV&&(oe=i.RGB9_E5),re===i.UNSIGNED_INT_10F_11F_11F_REV&&(oe=i.R11F_G11F_B10F)),N===i.RGBA){let Oe=ye?Io:wt.getTransfer(me);re===i.FLOAT&&(oe=i.RGBA32F),re===i.HALF_FLOAT&&(oe=i.RGBA16F),re===i.UNSIGNED_BYTE&&(oe=Oe===It?i.SRGB8_ALPHA8:i.RGBA8),re===i.UNSIGNED_SHORT_4_4_4_4&&(oe=i.RGBA4),re===i.UNSIGNED_SHORT_5_5_5_1&&(oe=i.RGB5_A1)}return(oe===i.R16F||oe===i.R32F||oe===i.RG16F||oe===i.RG32F||oe===i.RGBA16F||oe===i.RGBA32F)&&e.get("EXT_color_buffer_float"),oe}function M(V,N){let re;return V?N===null||N===Tr||N===qs?re=i.DEPTH24_STENCIL8:N===mi?re=i.DEPTH32F_STENCIL8:N===Ws&&(re=i.DEPTH24_STENCIL8,console.warn("DepthTexture: 16 bit depth attachment is not supported with stencil. Using 24-bit attachment.")):N===null||N===Tr||N===qs?re=i.DEPTH_COMPONENT24:N===mi?re=i.DEPTH_COMPONENT32F:N===Ws&&(re=i.DEPTH_COMPONENT16),re}function R(V,N){return y(V)===!0||V.isFramebufferTexture&&V.minFilter!==Cn&&V.minFilter!==Bn?Math.log2(Math.max(N.width,N.height))+1:V.mipmaps!==void 0&&V.mipmaps.length>0?V.mipmaps.length:V.isCompressedTexture&&Array.isArray(V.image)?N.mipmaps.length:1}function C(V){let N=V.target;N.removeEventListener("dispose",C),F(N),N.isVideoTexture&&p.delete(N)}function O(V){let N=V.target;N.removeEventListener("dispose",O),A(N)}function F(V){let N=n.get(V);if(N.__webglInit===void 0)return;let re=V.source,me=m.get(re);if(me){let ye=me[N.__cacheKey];ye.usedTimes--,ye.usedTimes===0&&P(V),Object.keys(me).length===0&&m.delete(re)}n.remove(V)}function P(V){let N=n.get(V);i.deleteTexture(N.__webglTexture);let re=V.source,me=m.get(re);delete me[N.__cacheKey],c.memory.textures--}function A(V){let N=n.get(V);if(V.depthTexture&&(V.depthTexture.dispose(),n.remove(V.depthTexture)),V.isWebGLCubeRenderTarget)for(let me=0;me<6;me++){if(Array.isArray(N.__webglFramebuffer[me]))for(let ye=0;ye<N.__webglFramebuffer[me].length;ye++)i.deleteFramebuffer(N.__webglFramebuffer[me][ye]);else i.deleteFramebuffer(N.__webglFramebuffer[me]);N.__webglDepthbuffer&&i.deleteRenderbuffer(N.__webglDepthbuffer[me])}else{if(Array.isArray(N.__webglFramebuffer))for(let me=0;me<N.__webglFramebuffer.length;me++)i.deleteFramebuffer(N.__webglFramebuffer[me]);else i.deleteFramebuffer(N.__webglFramebuffer);if(N.__webglDepthbuffer&&i.deleteRenderbuffer(N.__webglDepthbuffer),N.__webglMultisampledFramebuffer&&i.deleteFramebuffer(N.__webglMultisampledFramebuffer),N.__webglColorRenderbuffer)for(let me=0;me<N.__webglColorRenderbuffer.length;me++)N.__webglColorRenderbuffer[me]&&i.deleteRenderbuffer(N.__webglColorRenderbuffer[me]);N.__webglDepthRenderbuffer&&i.deleteRenderbuffer(N.__webglDepthRenderbuffer)}let re=V.textures;for(let me=0,ye=re.length;me<ye;me++){let oe=n.get(re[me]);oe.__webglTexture&&(i.deleteTexture(oe.__webglTexture),c.memory.textures--),n.remove(re[me])}n.remove(V)}let B=0;function U(){B=0}function H(){let V=B;return V>=r.maxTextures&&console.warn("THREE.WebGLTextures: Trying to use "+V+" texture units while this GPU supports only "+r.maxTextures),B+=1,V}function W(V){let N=[];return N.push(V.wrapS),N.push(V.wrapT),N.push(V.wrapR||0),N.push(V.magFilter),N.push(V.minFilter),N.push(V.anisotropy),N.push(V.internalFormat),N.push(V.format),N.push(V.type),N.push(V.generateMipmaps),N.push(V.premultiplyAlpha),N.push(V.flipY),N.push(V.unpackAlignment),N.push(V.colorSpace),N.join()}function Y(V,N){let re=n.get(V);if(V.isVideoTexture&&ht(V),V.isRenderTargetTexture===!1&&V.isExternalTexture!==!0&&V.version>0&&re.__version!==V.version){let me=V.image;if(me===null)console.warn("THREE.WebGLRenderer: Texture marked for update but no image data found.");else if(me.complete===!1)console.warn("THREE.WebGLRenderer: Texture marked for update but image is incomplete");else{le(re,V,N);return}}else V.isExternalTexture&&(re.__webglTexture=V.sourceTexture?V.sourceTexture:null);t.bindTexture(i.TEXTURE_2D,re.__webglTexture,i.TEXTURE0+N)}function q(V,N){let re=n.get(V);if(V.isRenderTargetTexture===!1&&V.version>0&&re.__version!==V.version){le(re,V,N);return}t.bindTexture(i.TEXTURE_2D_ARRAY,re.__webglTexture,i.TEXTURE0+N)}function $(V,N){let re=n.get(V);if(V.isRenderTargetTexture===!1&&V.version>0&&re.__version!==V.version){le(re,V,N);return}t.bindTexture(i.TEXTURE_3D,re.__webglTexture,i.TEXTURE0+N)}function G(V,N){let re=n.get(V);if(V.version>0&&re.__version!==V.version){ce(re,V,N);return}t.bindTexture(i.TEXTURE_CUBE_MAP,re.__webglTexture,i.TEXTURE0+N)}let j={[Ns]:i.REPEAT,[xr]:i.CLAMP_TO_EDGE,[_c]:i.MIRRORED_REPEAT},ie={[Cn]:i.NEAREST,[$p]:i.NEAREST_MIPMAP_NEAREST,[ia]:i.NEAREST_MIPMAP_LINEAR,[Bn]:i.LINEAR,[Zc]:i.LINEAR_MIPMAP_NEAREST,[ki]:i.LINEAR_MIPMAP_LINEAR},ge={[jp]:i.NEVER,[im]:i.ALWAYS,[Kp]:i.LESS,[Fu]:i.LEQUAL,[Qp]:i.EQUAL,[nm]:i.GEQUAL,[em]:i.GREATER,[tm]:i.NOTEQUAL};function De(V,N){if(N.type===mi&&e.has("OES_texture_float_linear")===!1&&(N.magFilter===Bn||N.magFilter===Zc||N.magFilter===ia||N.magFilter===ki||N.minFilter===Bn||N.minFilter===Zc||N.minFilter===ia||N.minFilter===ki)&&console.warn("THREE.WebGLRenderer: Unable to use linear filtering with floating point textures. OES_texture_float_linear not supported on this device."),i.texParameteri(V,i.TEXTURE_WRAP_S,j[N.wrapS]),i.texParameteri(V,i.TEXTURE_WRAP_T,j[N.wrapT]),(V===i.TEXTURE_3D||V===i.TEXTURE_2D_ARRAY)&&i.texParameteri(V,i.TEXTURE_WRAP_R,j[N.wrapR]),i.texParameteri(V,i.TEXTURE_MAG_FILTER,ie[N.magFilter]),i.texParameteri(V,i.TEXTURE_MIN_FILTER,ie[N.minFilter]),N.compareFunction&&(i.texParameteri(V,i.TEXTURE_COMPARE_MODE,i.COMPARE_REF_TO_TEXTURE),i.texParameteri(V,i.TEXTURE_COMPARE_FUNC,ge[N.compareFunction])),e.has("EXT_texture_filter_anisotropic")===!0){if(N.magFilter===Cn||N.minFilter!==ia&&N.minFilter!==ki||N.type===mi&&e.has("OES_texture_float_linear")===!1)return;if(N.anisotropy>1||n.get(N).__currentAnisotropy){let re=e.get("EXT_texture_filter_anisotropic");i.texParameterf(V,re.TEXTURE_MAX_ANISOTROPY_EXT,Math.min(N.anisotropy,r.getMaxAnisotropy())),n.get(N).__currentAnisotropy=N.anisotropy}}}function $e(V,N){let re=!1;V.__webglInit===void 0&&(V.__webglInit=!0,N.addEventListener("dispose",C));let me=N.source,ye=m.get(me);ye===void 0&&(ye={},m.set(me,ye));let oe=W(N);if(oe!==V.__cacheKey){ye[oe]===void 0&&(ye[oe]={texture:i.createTexture(),usedTimes:0},c.memory.textures++,re=!0),ye[oe].usedTimes++;let Oe=ye[V.__cacheKey];Oe!==void 0&&(ye[V.__cacheKey].usedTimes--,Oe.usedTimes===0&&P(N)),V.__cacheKey=oe,V.__webglTexture=ye[oe].texture}return re}function at(V,N,re){return Math.floor(Math.floor(V/re)/N)}function rt(V,N,re,me){let oe=V.updateRanges;if(oe.length===0)t.texSubImage2D(i.TEXTURE_2D,0,0,0,N.width,N.height,re,me,N.data);else{oe.sort((Te,Ue)=>Te.start-Ue.start);let Oe=0;for(let Te=1;Te<oe.length;Te++){let Ue=oe[Oe],it=oe[Te],Ze=Ue.start+Ue.count,Fe=at(it.start,N.width,4),ct=at(Ue.start,N.width,4);it.start<=Ze+1&&Fe===ct&&at(it.start+it.count-1,N.width,4)===Fe?Ue.count=Math.max(Ue.count,it.start+it.count-Ue.start):(++Oe,oe[Oe]=it)}oe.length=Oe+1;let Ae=i.getParameter(i.UNPACK_ROW_LENGTH),qe=i.getParameter(i.UNPACK_SKIP_PIXELS),Ye=i.getParameter(i.UNPACK_SKIP_ROWS);i.pixelStorei(i.UNPACK_ROW_LENGTH,N.width);for(let Te=0,Ue=oe.length;Te<Ue;Te++){let it=oe[Te],Ze=Math.floor(it.start/4),Fe=Math.ceil(it.count/4),ct=Ze%N.width,Z=Math.floor(Ze/N.width),Ee=Fe,Re=1;i.pixelStorei(i.UNPACK_SKIP_PIXELS,ct),i.pixelStorei(i.UNPACK_SKIP_ROWS,Z),t.texSubImage2D(i.TEXTURE_2D,0,ct,Z,Ee,Re,re,me,N.data)}V.clearUpdateRanges(),i.pixelStorei(i.UNPACK_ROW_LENGTH,Ae),i.pixelStorei(i.UNPACK_SKIP_PIXELS,qe),i.pixelStorei(i.UNPACK_SKIP_ROWS,Ye)}}function le(V,N,re){let me=i.TEXTURE_2D;(N.isDataArrayTexture||N.isCompressedArrayTexture)&&(me=i.TEXTURE_2D_ARRAY),N.isData3DTexture&&(me=i.TEXTURE_3D);let ye=$e(V,N),oe=N.source;t.bindTexture(me,V.__webglTexture,i.TEXTURE0+re);let Oe=n.get(oe);if(oe.version!==Oe.__version||ye===!0){t.activeTexture(i.TEXTURE0+re);let Ae=wt.getPrimaries(wt.workingColorSpace),qe=N.colorSpace===or?null:wt.getPrimaries(N.colorSpace),Ye=N.colorSpace===or||Ae===qe?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,N.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,N.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,N.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,Ye);let Te=b(N.image,!1,r.maxTextureSize);Te=Vt(N,Te);let Ue=s.convert(N.format,N.colorSpace),it=s.convert(N.type),Ze=w(N.internalFormat,Ue,it,N.colorSpace,N.isVideoTexture);De(me,N);let Fe,ct=N.mipmaps,Z=N.isVideoTexture!==!0,Ee=Oe.__version===void 0||ye===!0,Re=oe.dataReady,Ve=R(N,Te);if(N.isDepthTexture)Ze=M(N.format===$s,N.type),Ee&&(Z?t.texStorage2D(i.TEXTURE_2D,1,Ze,Te.width,Te.height):t.texImage2D(i.TEXTURE_2D,0,Ze,Te.width,Te.height,0,Ue,it,null));else if(N.isDataTexture)if(ct.length>0){Z&&Ee&&t.texStorage2D(i.TEXTURE_2D,Ve,Ze,ct[0].width,ct[0].height);for(let Me=0,_e=ct.length;Me<_e;Me++)Fe=ct[Me],Z?Re&&t.texSubImage2D(i.TEXTURE_2D,Me,0,0,Fe.width,Fe.height,Ue,it,Fe.data):t.texImage2D(i.TEXTURE_2D,Me,Ze,Fe.width,Fe.height,0,Ue,it,Fe.data);N.generateMipmaps=!1}else Z?(Ee&&t.texStorage2D(i.TEXTURE_2D,Ve,Ze,Te.width,Te.height),Re&&rt(N,Te,Ue,it)):t.texImage2D(i.TEXTURE_2D,0,Ze,Te.width,Te.height,0,Ue,it,Te.data);else if(N.isCompressedTexture)if(N.isCompressedArrayTexture){Z&&Ee&&t.texStorage3D(i.TEXTURE_2D_ARRAY,Ve,Ze,ct[0].width,ct[0].height,Te.depth);for(let Me=0,_e=ct.length;Me<_e;Me++)if(Fe=ct[Me],N.format!==Rn)if(Ue!==null)if(Z){if(Re)if(N.layerUpdates.size>0){let ze=Bu(Fe.width,Fe.height,N.format,N.type);for(let se of N.layerUpdates){let ue=Fe.data.subarray(se*ze/Fe.data.BYTES_PER_ELEMENT,(se+1)*ze/Fe.data.BYTES_PER_ELEMENT);t.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,Me,0,0,se,Fe.width,Fe.height,1,Ue,ue)}N.clearLayerUpdates()}else t.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,Me,0,0,0,Fe.width,Fe.height,Te.depth,Ue,Fe.data)}else t.compressedTexImage3D(i.TEXTURE_2D_ARRAY,Me,Ze,Fe.width,Fe.height,Te.depth,0,Fe.data,0,0);else console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()");else Z?Re&&t.texSubImage3D(i.TEXTURE_2D_ARRAY,Me,0,0,0,Fe.width,Fe.height,Te.depth,Ue,it,Fe.data):t.texImage3D(i.TEXTURE_2D_ARRAY,Me,Ze,Fe.width,Fe.height,Te.depth,0,Ue,it,Fe.data)}else{Z&&Ee&&t.texStorage2D(i.TEXTURE_2D,Ve,Ze,ct[0].width,ct[0].height);for(let Me=0,_e=ct.length;Me<_e;Me++)Fe=ct[Me],N.format!==Rn?Ue!==null?Z?Re&&t.compressedTexSubImage2D(i.TEXTURE_2D,Me,0,0,Fe.width,Fe.height,Ue,Fe.data):t.compressedTexImage2D(i.TEXTURE_2D,Me,Ze,Fe.width,Fe.height,0,Fe.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()"):Z?Re&&t.texSubImage2D(i.TEXTURE_2D,Me,0,0,Fe.width,Fe.height,Ue,it,Fe.data):t.texImage2D(i.TEXTURE_2D,Me,Ze,Fe.width,Fe.height,0,Ue,it,Fe.data)}else if(N.isDataArrayTexture)if(Z){if(Ee&&t.texStorage3D(i.TEXTURE_2D_ARRAY,Ve,Ze,Te.width,Te.height,Te.depth),Re)if(N.layerUpdates.size>0){let Me=Bu(Te.width,Te.height,N.format,N.type);for(let _e of N.layerUpdates){let ze=Te.data.subarray(_e*Me/Te.data.BYTES_PER_ELEMENT,(_e+1)*Me/Te.data.BYTES_PER_ELEMENT);t.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,_e,Te.width,Te.height,1,Ue,it,ze)}N.clearLayerUpdates()}else t.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,0,Te.width,Te.height,Te.depth,Ue,it,Te.data)}else t.texImage3D(i.TEXTURE_2D_ARRAY,0,Ze,Te.width,Te.height,Te.depth,0,Ue,it,Te.data);else if(N.isData3DTexture)Z?(Ee&&t.texStorage3D(i.TEXTURE_3D,Ve,Ze,Te.width,Te.height,Te.depth),Re&&t.texSubImage3D(i.TEXTURE_3D,0,0,0,0,Te.width,Te.height,Te.depth,Ue,it,Te.data)):t.texImage3D(i.TEXTURE_3D,0,Ze,Te.width,Te.height,Te.depth,0,Ue,it,Te.data);else if(N.isFramebufferTexture){if(Ee)if(Z)t.texStorage2D(i.TEXTURE_2D,Ve,Ze,Te.width,Te.height);else{let Me=Te.width,_e=Te.height;for(let ze=0;ze<Ve;ze++)t.texImage2D(i.TEXTURE_2D,ze,Ze,Me,_e,0,Ue,it,null),Me>>=1,_e>>=1}}else if(ct.length>0){if(Z&&Ee){let Me=Rt(ct[0]);t.texStorage2D(i.TEXTURE_2D,Ve,Ze,Me.width,Me.height)}for(let Me=0,_e=ct.length;Me<_e;Me++)Fe=ct[Me],Z?Re&&t.texSubImage2D(i.TEXTURE_2D,Me,0,0,Ue,it,Fe):t.texImage2D(i.TEXTURE_2D,Me,Ze,Ue,it,Fe);N.generateMipmaps=!1}else if(Z){if(Ee){let Me=Rt(Te);t.texStorage2D(i.TEXTURE_2D,Ve,Ze,Me.width,Me.height)}Re&&t.texSubImage2D(i.TEXTURE_2D,0,0,0,Ue,it,Te)}else t.texImage2D(i.TEXTURE_2D,0,Ze,Ue,it,Te);y(N)&&v(me),Oe.__version=oe.version,N.onUpdate&&N.onUpdate(N)}V.__version=N.version}function ce(V,N,re){if(N.image.length!==6)return;let me=$e(V,N),ye=N.source;t.bindTexture(i.TEXTURE_CUBE_MAP,V.__webglTexture,i.TEXTURE0+re);let oe=n.get(ye);if(ye.version!==oe.__version||me===!0){t.activeTexture(i.TEXTURE0+re);let Oe=wt.getPrimaries(wt.workingColorSpace),Ae=N.colorSpace===or?null:wt.getPrimaries(N.colorSpace),qe=N.colorSpace===or||Oe===Ae?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,N.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,N.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,N.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,qe);let Ye=N.isCompressedTexture||N.image[0].isCompressedTexture,Te=N.image[0]&&N.image[0].isDataTexture,Ue=[];for(let _e=0;_e<6;_e++)!Ye&&!Te?Ue[_e]=b(N.image[_e],!0,r.maxCubemapSize):Ue[_e]=Te?N.image[_e].image:N.image[_e],Ue[_e]=Vt(N,Ue[_e]);let it=Ue[0],Ze=s.convert(N.format,N.colorSpace),Fe=s.convert(N.type),ct=w(N.internalFormat,Ze,Fe,N.colorSpace),Z=N.isVideoTexture!==!0,Ee=oe.__version===void 0||me===!0,Re=ye.dataReady,Ve=R(N,it);De(i.TEXTURE_CUBE_MAP,N);let Me;if(Ye){Z&&Ee&&t.texStorage2D(i.TEXTURE_CUBE_MAP,Ve,ct,it.width,it.height);for(let _e=0;_e<6;_e++){Me=Ue[_e].mipmaps;for(let ze=0;ze<Me.length;ze++){let se=Me[ze];N.format!==Rn?Ze!==null?Z?Re&&t.compressedTexSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze,0,0,se.width,se.height,Ze,se.data):t.compressedTexImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze,ct,se.width,se.height,0,se.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .setTextureCube()"):Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze,0,0,se.width,se.height,Ze,Fe,se.data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze,ct,se.width,se.height,0,Ze,Fe,se.data)}}}else{if(Me=N.mipmaps,Z&&Ee){Me.length>0&&Ve++;let _e=Rt(Ue[0]);t.texStorage2D(i.TEXTURE_CUBE_MAP,Ve,ct,_e.width,_e.height)}for(let _e=0;_e<6;_e++)if(Te){Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,0,0,Ue[_e].width,Ue[_e].height,Ze,Fe,Ue[_e].data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,ct,Ue[_e].width,Ue[_e].height,0,Ze,Fe,Ue[_e].data);for(let ze=0;ze<Me.length;ze++){let ue=Me[ze].image[_e].image;Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze+1,0,0,ue.width,ue.height,Ze,Fe,ue.data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze+1,ct,ue.width,ue.height,0,Ze,Fe,ue.data)}}else{Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,0,0,Ze,Fe,Ue[_e]):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,ct,Ze,Fe,Ue[_e]);for(let ze=0;ze<Me.length;ze++){let se=Me[ze];Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze+1,0,0,Ze,Fe,se.image[_e]):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,ze+1,ct,Ze,Fe,se.image[_e])}}}y(N)&&v(i.TEXTURE_CUBE_MAP),oe.__version=ye.version,N.onUpdate&&N.onUpdate(N)}V.__version=N.version}function be(V,N,re,me,ye,oe){let Oe=s.convert(re.format,re.colorSpace),Ae=s.convert(re.type),qe=w(re.internalFormat,Oe,Ae,re.colorSpace),Ye=n.get(N),Te=n.get(re);if(Te.__renderTarget=N,!Ye.__hasExternalTextures){let Ue=Math.max(1,N.width>>oe),it=Math.max(1,N.height>>oe);ye===i.TEXTURE_3D||ye===i.TEXTURE_2D_ARRAY?t.texImage3D(ye,oe,qe,Ue,it,N.depth,0,Oe,Ae,null):t.texImage2D(ye,oe,qe,Ue,it,0,Oe,Ae,null)}t.bindFramebuffer(i.FRAMEBUFFER,V),ke(N)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,me,ye,Te.__webglTexture,0,Ct(N)):(ye===i.TEXTURE_2D||ye>=i.TEXTURE_CUBE_MAP_POSITIVE_X&&ye<=i.TEXTURE_CUBE_MAP_NEGATIVE_Z)&&i.framebufferTexture2D(i.FRAMEBUFFER,me,ye,Te.__webglTexture,oe),t.bindFramebuffer(i.FRAMEBUFFER,null)}function We(V,N,re){if(i.bindRenderbuffer(i.RENDERBUFFER,V),N.depthBuffer){let me=N.depthTexture,ye=me&&me.isDepthTexture?me.type:null,oe=M(N.stencilBuffer,ye),Oe=N.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,Ae=Ct(N);ke(N)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Ae,oe,N.width,N.height):re?i.renderbufferStorageMultisample(i.RENDERBUFFER,Ae,oe,N.width,N.height):i.renderbufferStorage(i.RENDERBUFFER,oe,N.width,N.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,Oe,i.RENDERBUFFER,V)}else{let me=N.textures;for(let ye=0;ye<me.length;ye++){let oe=me[ye],Oe=s.convert(oe.format,oe.colorSpace),Ae=s.convert(oe.type),qe=w(oe.internalFormat,Oe,Ae,oe.colorSpace),Ye=Ct(N);re&&ke(N)===!1?i.renderbufferStorageMultisample(i.RENDERBUFFER,Ye,qe,N.width,N.height):ke(N)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Ye,qe,N.width,N.height):i.renderbufferStorage(i.RENDERBUFFER,qe,N.width,N.height)}}i.bindRenderbuffer(i.RENDERBUFFER,null)}function Ce(V,N){if(N&&N.isWebGLCubeRenderTarget)throw new Error("Depth Texture with cube render targets is not supported");if(t.bindFramebuffer(i.FRAMEBUFFER,V),!(N.depthTexture&&N.depthTexture.isDepthTexture))throw new Error("renderTarget.depthTexture must be an instance of THREE.DepthTexture");let me=n.get(N.depthTexture);me.__renderTarget=N,(!me.__webglTexture||N.depthTexture.image.width!==N.width||N.depthTexture.image.height!==N.height)&&(N.depthTexture.image.width=N.width,N.depthTexture.image.height=N.height,N.depthTexture.needsUpdate=!0),Y(N.depthTexture,0);let ye=me.__webglTexture,oe=Ct(N);if(N.depthTexture.format===Os)ke(N)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,ye,0,oe):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,ye,0);else if(N.depthTexture.format===$s)ke(N)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,ye,0,oe):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,ye,0);else throw new Error("Unknown depthTexture format")}function de(V){let N=n.get(V),re=V.isWebGLCubeRenderTarget===!0;if(N.__boundDepthTexture!==V.depthTexture){let me=V.depthTexture;if(N.__depthDisposeCallback&&N.__depthDisposeCallback(),me){let ye=()=>{delete N.__boundDepthTexture,delete N.__depthDisposeCallback,me.removeEventListener("dispose",ye)};me.addEventListener("dispose",ye),N.__depthDisposeCallback=ye}N.__boundDepthTexture=me}if(V.depthTexture&&!N.__autoAllocateDepthBuffer){if(re)throw new Error("target.depthTexture not supported in Cube render targets");let me=V.texture.mipmaps;me&&me.length>0?Ce(N.__webglFramebuffer[0],V):Ce(N.__webglFramebuffer,V)}else if(re){N.__webglDepthbuffer=[];for(let me=0;me<6;me++)if(t.bindFramebuffer(i.FRAMEBUFFER,N.__webglFramebuffer[me]),N.__webglDepthbuffer[me]===void 0)N.__webglDepthbuffer[me]=i.createRenderbuffer(),We(N.__webglDepthbuffer[me],V,!1);else{let ye=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,oe=N.__webglDepthbuffer[me];i.bindRenderbuffer(i.RENDERBUFFER,oe),i.framebufferRenderbuffer(i.FRAMEBUFFER,ye,i.RENDERBUFFER,oe)}}else{let me=V.texture.mipmaps;if(me&&me.length>0?t.bindFramebuffer(i.FRAMEBUFFER,N.__webglFramebuffer[0]):t.bindFramebuffer(i.FRAMEBUFFER,N.__webglFramebuffer),N.__webglDepthbuffer===void 0)N.__webglDepthbuffer=i.createRenderbuffer(),We(N.__webglDepthbuffer,V,!1);else{let ye=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,oe=N.__webglDepthbuffer;i.bindRenderbuffer(i.RENDERBUFFER,oe),i.framebufferRenderbuffer(i.FRAMEBUFFER,ye,i.RENDERBUFFER,oe)}}t.bindFramebuffer(i.FRAMEBUFFER,null)}function Pe(V,N,re){let me=n.get(V);N!==void 0&&be(me.__webglFramebuffer,V,V.texture,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,0),re!==void 0&&de(V)}function X(V){let N=V.texture,re=n.get(V),me=n.get(N);V.addEventListener("dispose",O);let ye=V.textures,oe=V.isWebGLCubeRenderTarget===!0,Oe=ye.length>1;if(Oe||(me.__webglTexture===void 0&&(me.__webglTexture=i.createTexture()),me.__version=N.version,c.memory.textures++),oe){re.__webglFramebuffer=[];for(let Ae=0;Ae<6;Ae++)if(N.mipmaps&&N.mipmaps.length>0){re.__webglFramebuffer[Ae]=[];for(let qe=0;qe<N.mipmaps.length;qe++)re.__webglFramebuffer[Ae][qe]=i.createFramebuffer()}else re.__webglFramebuffer[Ae]=i.createFramebuffer()}else{if(N.mipmaps&&N.mipmaps.length>0){re.__webglFramebuffer=[];for(let Ae=0;Ae<N.mipmaps.length;Ae++)re.__webglFramebuffer[Ae]=i.createFramebuffer()}else re.__webglFramebuffer=i.createFramebuffer();if(Oe)for(let Ae=0,qe=ye.length;Ae<qe;Ae++){let Ye=n.get(ye[Ae]);Ye.__webglTexture===void 0&&(Ye.__webglTexture=i.createTexture(),c.memory.textures++)}if(V.samples>0&&ke(V)===!1){re.__webglMultisampledFramebuffer=i.createFramebuffer(),re.__webglColorRenderbuffer=[],t.bindFramebuffer(i.FRAMEBUFFER,re.__webglMultisampledFramebuffer);for(let Ae=0;Ae<ye.length;Ae++){let qe=ye[Ae];re.__webglColorRenderbuffer[Ae]=i.createRenderbuffer(),i.bindRenderbuffer(i.RENDERBUFFER,re.__webglColorRenderbuffer[Ae]);let Ye=s.convert(qe.format,qe.colorSpace),Te=s.convert(qe.type),Ue=w(qe.internalFormat,Ye,Te,qe.colorSpace,V.isXRRenderTarget===!0),it=Ct(V);i.renderbufferStorageMultisample(i.RENDERBUFFER,it,Ue,V.width,V.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ae,i.RENDERBUFFER,re.__webglColorRenderbuffer[Ae])}i.bindRenderbuffer(i.RENDERBUFFER,null),V.depthBuffer&&(re.__webglDepthRenderbuffer=i.createRenderbuffer(),We(re.__webglDepthRenderbuffer,V,!0)),t.bindFramebuffer(i.FRAMEBUFFER,null)}}if(oe){t.bindTexture(i.TEXTURE_CUBE_MAP,me.__webglTexture),De(i.TEXTURE_CUBE_MAP,N);for(let Ae=0;Ae<6;Ae++)if(N.mipmaps&&N.mipmaps.length>0)for(let qe=0;qe<N.mipmaps.length;qe++)be(re.__webglFramebuffer[Ae][qe],V,N,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Ae,qe);else be(re.__webglFramebuffer[Ae],V,N,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Ae,0);y(N)&&v(i.TEXTURE_CUBE_MAP),t.unbindTexture()}else if(Oe){for(let Ae=0,qe=ye.length;Ae<qe;Ae++){let Ye=ye[Ae],Te=n.get(Ye),Ue=i.TEXTURE_2D;(V.isWebGL3DRenderTarget||V.isWebGLArrayRenderTarget)&&(Ue=V.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),t.bindTexture(Ue,Te.__webglTexture),De(Ue,Ye),be(re.__webglFramebuffer,V,Ye,i.COLOR_ATTACHMENT0+Ae,Ue,0),y(Ye)&&v(Ue)}t.unbindTexture()}else{let Ae=i.TEXTURE_2D;if((V.isWebGL3DRenderTarget||V.isWebGLArrayRenderTarget)&&(Ae=V.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),t.bindTexture(Ae,me.__webglTexture),De(Ae,N),N.mipmaps&&N.mipmaps.length>0)for(let qe=0;qe<N.mipmaps.length;qe++)be(re.__webglFramebuffer[qe],V,N,i.COLOR_ATTACHMENT0,Ae,qe);else be(re.__webglFramebuffer,V,N,i.COLOR_ATTACHMENT0,Ae,0);y(N)&&v(Ae),t.unbindTexture()}V.depthBuffer&&de(V)}function st(V){let N=V.textures;for(let re=0,me=N.length;re<me;re++){let ye=N[re];if(y(ye)){let oe=T(V),Oe=n.get(ye).__webglTexture;t.bindTexture(oe,Oe),v(oe),t.unbindTexture()}}}let He=[],je=[];function Be(V){if(V.samples>0){if(ke(V)===!1){let N=V.textures,re=V.width,me=V.height,ye=i.COLOR_BUFFER_BIT,oe=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,Oe=n.get(V),Ae=N.length>1;if(Ae)for(let Ye=0;Ye<N.length;Ye++)t.bindFramebuffer(i.FRAMEBUFFER,Oe.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.RENDERBUFFER,null),t.bindFramebuffer(i.FRAMEBUFFER,Oe.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.TEXTURE_2D,null,0);t.bindFramebuffer(i.READ_FRAMEBUFFER,Oe.__webglMultisampledFramebuffer);let qe=V.texture.mipmaps;qe&&qe.length>0?t.bindFramebuffer(i.DRAW_FRAMEBUFFER,Oe.__webglFramebuffer[0]):t.bindFramebuffer(i.DRAW_FRAMEBUFFER,Oe.__webglFramebuffer);for(let Ye=0;Ye<N.length;Ye++){if(V.resolveDepthBuffer&&(V.depthBuffer&&(ye|=i.DEPTH_BUFFER_BIT),V.stencilBuffer&&V.resolveStencilBuffer&&(ye|=i.STENCIL_BUFFER_BIT)),Ae){i.framebufferRenderbuffer(i.READ_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.RENDERBUFFER,Oe.__webglColorRenderbuffer[Ye]);let Te=n.get(N[Ye]).__webglTexture;i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,Te,0)}i.blitFramebuffer(0,0,re,me,0,0,re,me,ye,i.NEAREST),u===!0&&(He.length=0,je.length=0,He.push(i.COLOR_ATTACHMENT0+Ye),V.depthBuffer&&V.resolveDepthBuffer===!1&&(He.push(oe),je.push(oe),i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,je)),i.invalidateFramebuffer(i.READ_FRAMEBUFFER,He))}if(t.bindFramebuffer(i.READ_FRAMEBUFFER,null),t.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),Ae)for(let Ye=0;Ye<N.length;Ye++){t.bindFramebuffer(i.FRAMEBUFFER,Oe.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.RENDERBUFFER,Oe.__webglColorRenderbuffer[Ye]);let Te=n.get(N[Ye]).__webglTexture;t.bindFramebuffer(i.FRAMEBUFFER,Oe.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.TEXTURE_2D,Te,0)}t.bindFramebuffer(i.DRAW_FRAMEBUFFER,Oe.__webglMultisampledFramebuffer)}else if(V.depthBuffer&&V.resolveDepthBuffer===!1&&u){let N=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT;i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,[N])}}}function Ct(V){return Math.min(r.maxSamples,V.samples)}function ke(V){let N=n.get(V);return V.samples>0&&e.has("WEBGL_multisampled_render_to_texture")===!0&&N.__useRenderToTexture!==!1}function ht(V){let N=c.render.frame;p.get(V)!==N&&(p.set(V,N),V.update())}function Vt(V,N){let re=V.colorSpace,me=V.format,ye=V.type;return V.isCompressedTexture===!0||V.isVideoTexture===!0||re!==Yr&&re!==or&&(wt.getTransfer(re)===It?(me!==Rn||ye!==pi)&&console.warn("THREE.WebGLTextures: sRGB encoded textures have to use RGBAFormat and UnsignedByteType."):console.error("THREE.WebGLTextures: Unsupported texture color space:",re)),N}function Rt(V){return typeof HTMLImageElement<"u"&&V instanceof HTMLImageElement?(h.width=V.naturalWidth||V.width,h.height=V.naturalHeight||V.height):typeof VideoFrame<"u"&&V instanceof VideoFrame?(h.width=V.displayWidth,h.height=V.displayHeight):(h.width=V.width,h.height=V.height),h}this.allocateTextureUnit=H,this.resetTextureUnits=U,this.setTexture2D=Y,this.setTexture2DArray=q,this.setTexture3D=$,this.setTextureCube=G,this.rebindTextures=Pe,this.setupRenderTarget=X,this.updateRenderTargetMipmap=st,this.updateMultisampleRenderTarget=Be,this.setupDepthRenderbuffer=de,this.setupFrameBufferTexture=be,this.useMultisampledRTT=ke}function aw(i,e){function t(n,r=or){let s,c=wt.getTransfer(r);if(n===pi)return i.UNSIGNED_BYTE;if(n===jc)return i.UNSIGNED_SHORT_4_4_4_4;if(n===Kc)return i.UNSIGNED_SHORT_5_5_5_1;if(n===Cu)return i.UNSIGNED_INT_5_9_9_9_REV;if(n===Ru)return i.UNSIGNED_INT_10F_11F_11F_REV;if(n===Tu)return i.BYTE;if(n===Au)return i.SHORT;if(n===Ws)return i.UNSIGNED_SHORT;if(n===Jc)return i.INT;if(n===Tr)return i.UNSIGNED_INT;if(n===mi)return i.FLOAT;if(n===Xs)return i.HALF_FLOAT;if(n===Pu)return i.ALPHA;if(n===Iu)return i.RGB;if(n===Rn)return i.RGBA;if(n===Os)return i.DEPTH_COMPONENT;if(n===$s)return i.DEPTH_STENCIL;if(n===Qc)return i.RED;if(n===el)return i.RED_INTEGER;if(n===Du)return i.RG;if(n===tl)return i.RG_INTEGER;if(n===nl)return i.RGBA_INTEGER;if(n===ra||n===sa||n===oa||n===aa)if(c===It)if(s=e.get("WEBGL_compressed_texture_s3tc_srgb"),s!==null){if(n===ra)return s.COMPRESSED_SRGB_S3TC_DXT1_EXT;if(n===sa)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT;if(n===oa)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT;if(n===aa)return s.COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT}else return null;else if(s=e.get("WEBGL_compressed_texture_s3tc"),s!==null){if(n===ra)return s.COMPRESSED_RGB_S3TC_DXT1_EXT;if(n===sa)return s.COMPRESSED_RGBA_S3TC_DXT1_EXT;if(n===oa)return s.COMPRESSED_RGBA_S3TC_DXT3_EXT;if(n===aa)return s.COMPRESSED_RGBA_S3TC_DXT5_EXT}else return null;if(n===il||n===rl||n===sl||n===ol)if(s=e.get("WEBGL_compressed_texture_pvrtc"),s!==null){if(n===il)return s.COMPRESSED_RGB_PVRTC_4BPPV1_IMG;if(n===rl)return s.COMPRESSED_RGB_PVRTC_2BPPV1_IMG;if(n===sl)return s.COMPRESSED_RGBA_PVRTC_4BPPV1_IMG;if(n===ol)return s.COMPRESSED_RGBA_PVRTC_2BPPV1_IMG}else return null;if(n===al||n===cl||n===ll)if(s=e.get("WEBGL_compressed_texture_etc"),s!==null){if(n===al||n===cl)return c===It?s.COMPRESSED_SRGB8_ETC2:s.COMPRESSED_RGB8_ETC2;if(n===ll)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ETC2_EAC:s.COMPRESSED_RGBA8_ETC2_EAC}else return null;if(n===hl||n===ul||n===fl||n===dl||n===pl||n===ml||n===gl||n===_l||n===vl||n===yl||n===xl||n===Sl||n===bl||n===Ml)if(s=e.get("WEBGL_compressed_texture_astc"),s!==null){if(n===hl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_4x4_KHR:s.COMPRESSED_RGBA_ASTC_4x4_KHR;if(n===ul)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_5x4_KHR:s.COMPRESSED_RGBA_ASTC_5x4_KHR;if(n===fl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_5x5_KHR:s.COMPRESSED_RGBA_ASTC_5x5_KHR;if(n===dl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_6x5_KHR:s.COMPRESSED_RGBA_ASTC_6x5_KHR;if(n===pl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_6x6_KHR:s.COMPRESSED_RGBA_ASTC_6x6_KHR;if(n===ml)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x5_KHR:s.COMPRESSED_RGBA_ASTC_8x5_KHR;if(n===gl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x6_KHR:s.COMPRESSED_RGBA_ASTC_8x6_KHR;if(n===_l)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_8x8_KHR:s.COMPRESSED_RGBA_ASTC_8x8_KHR;if(n===vl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x5_KHR:s.COMPRESSED_RGBA_ASTC_10x5_KHR;if(n===yl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x6_KHR:s.COMPRESSED_RGBA_ASTC_10x6_KHR;if(n===xl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x8_KHR:s.COMPRESSED_RGBA_ASTC_10x8_KHR;if(n===Sl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_10x10_KHR:s.COMPRESSED_RGBA_ASTC_10x10_KHR;if(n===bl)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_12x10_KHR:s.COMPRESSED_RGBA_ASTC_12x10_KHR;if(n===Ml)return c===It?s.COMPRESSED_SRGB8_ALPHA8_ASTC_12x12_KHR:s.COMPRESSED_RGBA_ASTC_12x12_KHR}else return null;if(n===wl||n===El||n===Tl)if(s=e.get("EXT_texture_compression_bptc"),s!==null){if(n===wl)return c===It?s.COMPRESSED_SRGB_ALPHA_BPTC_UNORM_EXT:s.COMPRESSED_RGBA_BPTC_UNORM_EXT;if(n===El)return s.COMPRESSED_RGB_BPTC_SIGNED_FLOAT_EXT;if(n===Tl)return s.COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT_EXT}else return null;if(n===Al||n===Cl||n===Rl||n===Pl)if(s=e.get("EXT_texture_compression_rgtc"),s!==null){if(n===Al)return s.COMPRESSED_RED_RGTC1_EXT;if(n===Cl)return s.COMPRESSED_SIGNED_RED_RGTC1_EXT;if(n===Rl)return s.COMPRESSED_RED_GREEN_RGTC2_EXT;if(n===Pl)return s.COMPRESSED_SIGNED_RED_GREEN_RGTC2_EXT}else return null;return n===qs?i.UNSIGNED_INT_24_8:i[n]!==void 0?i[n]:null}return{convert:t}}var cw=`
void main() {

	gl_Position = vec4( position, 1.0 );

}`,lw=`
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

}`,Ku=class{constructor(){this.texture=null,this.mesh=null,this.depthNear=0,this.depthFar=0}init(e,t){if(this.texture===null){let n=new qo(e.texture);(e.depthNear!==t.depthNear||e.depthFar!==t.depthFar)&&(this.depthNear=e.depthNear,this.depthFar=e.depthFar),this.texture=n}}getMesh(e){if(this.texture!==null&&this.mesh===null){let t=e.cameras[0].viewport,n=new fi({vertexShader:cw,fragmentShader:lw,uniforms:{depthColor:{value:this.texture},depthWidth:{value:t.z},depthHeight:{value:t.w}}});this.mesh=new kt(new Mr(20,20),n)}return this.mesh}reset(){this.texture=null,this.mesh=null}getDepthTexture(){return this.texture}},Qu=class extends nr{constructor(e,t){super();let n=this,r=null,s=1,c=null,l="local-floor",u=1,h=null,p=null,f=null,m=null,g=null,x=null,b=typeof XRWebGLBinding<"u",y=new Ku,v={},T=t.getContextAttributes(),w=null,M=null,R=[],C=[],O=new dt,F=null,P=new Sn;P.viewport=new Pt;let A=new Sn;A.viewport=new Pt;let B=[P,A],U=new kc,H=null,W=null;this.cameraAutoUpdate=!0,this.enabled=!1,this.isPresenting=!1,this.getController=function(le){let ce=R[le];return ce===void 0&&(ce=new zs,R[le]=ce),ce.getTargetRaySpace()},this.getControllerGrip=function(le){let ce=R[le];return ce===void 0&&(ce=new zs,R[le]=ce),ce.getGripSpace()},this.getHand=function(le){let ce=R[le];return ce===void 0&&(ce=new zs,R[le]=ce),ce.getHandSpace()};function Y(le){let ce=C.indexOf(le.inputSource);if(ce===-1)return;let be=R[ce];be!==void 0&&(be.update(le.inputSource,le.frame,h||c),be.dispatchEvent({type:le.type,data:le.inputSource}))}function q(){r.removeEventListener("select",Y),r.removeEventListener("selectstart",Y),r.removeEventListener("selectend",Y),r.removeEventListener("squeeze",Y),r.removeEventListener("squeezestart",Y),r.removeEventListener("squeezeend",Y),r.removeEventListener("end",q),r.removeEventListener("inputsourceschange",$);for(let le=0;le<R.length;le++){let ce=C[le];ce!==null&&(C[le]=null,R[le].disconnect(ce))}H=null,W=null,y.reset();for(let le in v)delete v[le];e.setRenderTarget(w),g=null,m=null,f=null,r=null,M=null,rt.stop(),n.isPresenting=!1,e.setPixelRatio(F),e.setSize(O.width,O.height,!1),n.dispatchEvent({type:"sessionend"})}this.setFramebufferScaleFactor=function(le){s=le,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change framebuffer scale while presenting.")},this.setReferenceSpaceType=function(le){l=le,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change reference space type while presenting.")},this.getReferenceSpace=function(){return h||c},this.setReferenceSpace=function(le){h=le},this.getBaseLayer=function(){return m!==null?m:g},this.getBinding=function(){return f===null&&b&&(f=new XRWebGLBinding(r,t)),f},this.getFrame=function(){return x},this.getSession=function(){return r},this.setSession=async function(le){if(r=le,r!==null){if(w=e.getRenderTarget(),r.addEventListener("select",Y),r.addEventListener("selectstart",Y),r.addEventListener("selectend",Y),r.addEventListener("squeeze",Y),r.addEventListener("squeezestart",Y),r.addEventListener("squeezeend",Y),r.addEventListener("end",q),r.addEventListener("inputsourceschange",$),T.xrCompatible!==!0&&await t.makeXRCompatible(),F=e.getPixelRatio(),e.getSize(O),b&&"createProjectionLayer"in XRWebGLBinding.prototype){let be=null,We=null,Ce=null;T.depth&&(Ce=T.stencil?t.DEPTH24_STENCIL8:t.DEPTH_COMPONENT24,be=T.stencil?$s:Os,We=T.stencil?qs:Tr);let de={colorFormat:t.RGBA8,depthFormat:Ce,scaleFactor:s};f=this.getBinding(),m=f.createProjectionLayer(de),r.updateRenderState({layers:[m]}),e.setPixelRatio(1),e.setSize(m.textureWidth,m.textureHeight,!1),M=new Li(m.textureWidth,m.textureHeight,{format:Rn,type:pi,depthTexture:new Xo(m.textureWidth,m.textureHeight,We,void 0,void 0,void 0,void 0,void 0,void 0,be),stencilBuffer:T.stencil,colorSpace:e.outputColorSpace,samples:T.antialias?4:0,resolveDepthBuffer:m.ignoreDepthValues===!1,resolveStencilBuffer:m.ignoreDepthValues===!1})}else{let be={antialias:T.antialias,alpha:!0,depth:T.depth,stencil:T.stencil,framebufferScaleFactor:s};g=new XRWebGLLayer(r,t,be),r.updateRenderState({baseLayer:g}),e.setPixelRatio(1),e.setSize(g.framebufferWidth,g.framebufferHeight,!1),M=new Li(g.framebufferWidth,g.framebufferHeight,{format:Rn,type:pi,colorSpace:e.outputColorSpace,stencilBuffer:T.stencil,resolveDepthBuffer:g.ignoreDepthValues===!1,resolveStencilBuffer:g.ignoreDepthValues===!1})}M.isXRRenderTarget=!0,this.setFoveation(u),h=null,c=await r.requestReferenceSpace(l),rt.setContext(r),rt.start(),n.isPresenting=!0,n.dispatchEvent({type:"sessionstart"})}},this.getEnvironmentBlendMode=function(){if(r!==null)return r.environmentBlendMode},this.getDepthTexture=function(){return y.getDepthTexture()};function $(le){for(let ce=0;ce<le.removed.length;ce++){let be=le.removed[ce],We=C.indexOf(be);We>=0&&(C[We]=null,R[We].disconnect(be))}for(let ce=0;ce<le.added.length;ce++){let be=le.added[ce],We=C.indexOf(be);if(We===-1){for(let de=0;de<R.length;de++)if(de>=C.length){C.push(be),We=de;break}else if(C[de]===null){C[de]=be,We=de;break}if(We===-1)break}let Ce=R[We];Ce&&Ce.connect(be)}}let G=new K,j=new K;function ie(le,ce,be){G.setFromMatrixPosition(ce.matrixWorld),j.setFromMatrixPosition(be.matrixWorld);let We=G.distanceTo(j),Ce=ce.projectionMatrix.elements,de=be.projectionMatrix.elements,Pe=Ce[14]/(Ce[10]-1),X=Ce[14]/(Ce[10]+1),st=(Ce[9]+1)/Ce[5],He=(Ce[9]-1)/Ce[5],je=(Ce[8]-1)/Ce[0],Be=(de[8]+1)/de[0],Ct=Pe*je,ke=Pe*Be,ht=We/(-je+Be),Vt=ht*-je;if(ce.matrixWorld.decompose(le.position,le.quaternion,le.scale),le.translateX(Vt),le.translateZ(ht),le.matrixWorld.compose(le.position,le.quaternion,le.scale),le.matrixWorldInverse.copy(le.matrixWorld).invert(),Ce[10]===-1)le.projectionMatrix.copy(ce.projectionMatrix),le.projectionMatrixInverse.copy(ce.projectionMatrixInverse);else{let Rt=Pe+ht,V=X+ht,N=Ct-Vt,re=ke+(We-Vt),me=st*X/V*Rt,ye=He*X/V*Rt;le.projectionMatrix.makePerspective(N,re,me,ye,Rt,V),le.projectionMatrixInverse.copy(le.projectionMatrix).invert()}}function ge(le,ce){ce===null?le.matrixWorld.copy(le.matrix):le.matrixWorld.multiplyMatrices(ce.matrixWorld,le.matrix),le.matrixWorldInverse.copy(le.matrixWorld).invert()}this.updateCamera=function(le){if(r===null)return;let ce=le.near,be=le.far;y.texture!==null&&(y.depthNear>0&&(ce=y.depthNear),y.depthFar>0&&(be=y.depthFar)),U.near=A.near=P.near=ce,U.far=A.far=P.far=be,(H!==U.near||W!==U.far)&&(r.updateRenderState({depthNear:U.near,depthFar:U.far}),H=U.near,W=U.far),U.layers.mask=le.layers.mask|6,P.layers.mask=U.layers.mask&3,A.layers.mask=U.layers.mask&5;let We=le.parent,Ce=U.cameras;ge(U,We);for(let de=0;de<Ce.length;de++)ge(Ce[de],We);Ce.length===2?ie(U,P,A):U.projectionMatrix.copy(P.projectionMatrix),De(le,U,We)};function De(le,ce,be){be===null?le.matrix.copy(ce.matrixWorld):(le.matrix.copy(be.matrixWorld),le.matrix.invert(),le.matrix.multiply(ce.matrixWorld)),le.matrix.decompose(le.position,le.quaternion,le.scale),le.updateMatrixWorld(!0),le.projectionMatrix.copy(ce.projectionMatrix),le.projectionMatrixInverse.copy(ce.projectionMatrixInverse),le.isPerspectiveCamera&&(le.fov=yc*2*Math.atan(1/le.projectionMatrix.elements[5]),le.zoom=1)}this.getCamera=function(){return U},this.getFoveation=function(){if(!(m===null&&g===null))return u},this.setFoveation=function(le){u=le,m!==null&&(m.fixedFoveation=le),g!==null&&g.fixedFoveation!==void 0&&(g.fixedFoveation=le)},this.hasDepthSensing=function(){return y.texture!==null},this.getDepthSensingMesh=function(){return y.getMesh(U)},this.getCameraTexture=function(le){return v[le]};let $e=null;function at(le,ce){if(p=ce.getViewerPose(h||c),x=ce,p!==null){let be=p.views;g!==null&&(e.setRenderTargetFramebuffer(M,g.framebuffer),e.setRenderTarget(M));let We=!1;be.length!==U.cameras.length&&(U.cameras.length=0,We=!0);for(let X=0;X<be.length;X++){let st=be[X],He=null;if(g!==null)He=g.getViewport(st);else{let Be=f.getViewSubImage(m,st);He=Be.viewport,X===0&&(e.setRenderTargetTextures(M,Be.colorTexture,Be.depthStencilTexture),e.setRenderTarget(M))}let je=B[X];je===void 0&&(je=new Sn,je.layers.enable(X),je.viewport=new Pt,B[X]=je),je.matrix.fromArray(st.transform.matrix),je.matrix.decompose(je.position,je.quaternion,je.scale),je.projectionMatrix.fromArray(st.projectionMatrix),je.projectionMatrixInverse.copy(je.projectionMatrix).invert(),je.viewport.set(He.x,He.y,He.width,He.height),X===0&&(U.matrix.copy(je.matrix),U.matrix.decompose(U.position,U.quaternion,U.scale)),We===!0&&U.cameras.push(je)}let Ce=r.enabledFeatures;if(Ce&&Ce.includes("depth-sensing")&&r.depthUsage=="gpu-optimized"&&b){f=n.getBinding();let X=f.getDepthInformation(be[0]);X&&X.isValid&&X.texture&&y.init(X,r.renderState)}if(Ce&&Ce.includes("camera-access")&&b){e.state.unbindTexture(),f=n.getBinding();for(let X=0;X<be.length;X++){let st=be[X].camera;if(st){let He=v[st];He||(He=new qo,v[st]=He);let je=f.getCameraImage(st);He.sourceTexture=je}}}}for(let be=0;be<R.length;be++){let We=C[be],Ce=R[be];We!==null&&Ce!==void 0&&Ce.update(We,ce,h||c)}$e&&$e(le,ce),ce.detectedPlanes&&n.dispatchEvent({type:"planesdetected",data:ce}),x=null}let rt=new Fm;rt.setAnimationLoop(at),this.setAnimationLoop=function(le){$e=le},this.dispose=function(){}}},ts=new Mn,hw=new Dt;function uw(i,e){function t(y,v){y.matrixAutoUpdate===!0&&y.updateMatrix(),v.value.copy(y.matrix)}function n(y,v){v.color.getRGB(y.fogColor.value,Nu(i)),v.isFog?(y.fogNear.value=v.near,y.fogFar.value=v.far):v.isFogExp2&&(y.fogDensity.value=v.density)}function r(y,v,T,w,M){v.isMeshBasicMaterial||v.isMeshLambertMaterial?s(y,v):v.isMeshToonMaterial?(s(y,v),f(y,v)):v.isMeshPhongMaterial?(s(y,v),p(y,v)):v.isMeshStandardMaterial?(s(y,v),m(y,v),v.isMeshPhysicalMaterial&&g(y,v,M)):v.isMeshMatcapMaterial?(s(y,v),x(y,v)):v.isMeshDepthMaterial?s(y,v):v.isMeshDistanceMaterial?(s(y,v),b(y,v)):v.isMeshNormalMaterial?s(y,v):v.isLineBasicMaterial?(c(y,v),v.isLineDashedMaterial&&l(y,v)):v.isPointsMaterial?u(y,v,T,w):v.isSpriteMaterial?h(y,v):v.isShadowMaterial?(y.color.value.copy(v.color),y.opacity.value=v.opacity):v.isShaderMaterial&&(v.uniformsNeedUpdate=!1)}function s(y,v){y.opacity.value=v.opacity,v.color&&y.diffuse.value.copy(v.color),v.emissive&&y.emissive.value.copy(v.emissive).multiplyScalar(v.emissiveIntensity),v.map&&(y.map.value=v.map,t(v.map,y.mapTransform)),v.alphaMap&&(y.alphaMap.value=v.alphaMap,t(v.alphaMap,y.alphaMapTransform)),v.bumpMap&&(y.bumpMap.value=v.bumpMap,t(v.bumpMap,y.bumpMapTransform),y.bumpScale.value=v.bumpScale,v.side===cn&&(y.bumpScale.value*=-1)),v.normalMap&&(y.normalMap.value=v.normalMap,t(v.normalMap,y.normalMapTransform),y.normalScale.value.copy(v.normalScale),v.side===cn&&y.normalScale.value.negate()),v.displacementMap&&(y.displacementMap.value=v.displacementMap,t(v.displacementMap,y.displacementMapTransform),y.displacementScale.value=v.displacementScale,y.displacementBias.value=v.displacementBias),v.emissiveMap&&(y.emissiveMap.value=v.emissiveMap,t(v.emissiveMap,y.emissiveMapTransform)),v.specularMap&&(y.specularMap.value=v.specularMap,t(v.specularMap,y.specularMapTransform)),v.alphaTest>0&&(y.alphaTest.value=v.alphaTest);let T=e.get(v),w=T.envMap,M=T.envMapRotation;w&&(y.envMap.value=w,ts.copy(M),ts.x*=-1,ts.y*=-1,ts.z*=-1,w.isCubeTexture&&w.isRenderTargetTexture===!1&&(ts.y*=-1,ts.z*=-1),y.envMapRotation.value.setFromMatrix4(hw.makeRotationFromEuler(ts)),y.flipEnvMap.value=w.isCubeTexture&&w.isRenderTargetTexture===!1?-1:1,y.reflectivity.value=v.reflectivity,y.ior.value=v.ior,y.refractionRatio.value=v.refractionRatio),v.lightMap&&(y.lightMap.value=v.lightMap,y.lightMapIntensity.value=v.lightMapIntensity,t(v.lightMap,y.lightMapTransform)),v.aoMap&&(y.aoMap.value=v.aoMap,y.aoMapIntensity.value=v.aoMapIntensity,t(v.aoMap,y.aoMapTransform))}function c(y,v){y.diffuse.value.copy(v.color),y.opacity.value=v.opacity,v.map&&(y.map.value=v.map,t(v.map,y.mapTransform))}function l(y,v){y.dashSize.value=v.dashSize,y.totalSize.value=v.dashSize+v.gapSize,y.scale.value=v.scale}function u(y,v,T,w){y.diffuse.value.copy(v.color),y.opacity.value=v.opacity,y.size.value=v.size*T,y.scale.value=w*.5,v.map&&(y.map.value=v.map,t(v.map,y.uvTransform)),v.alphaMap&&(y.alphaMap.value=v.alphaMap,t(v.alphaMap,y.alphaMapTransform)),v.alphaTest>0&&(y.alphaTest.value=v.alphaTest)}function h(y,v){y.diffuse.value.copy(v.color),y.opacity.value=v.opacity,y.rotation.value=v.rotation,v.map&&(y.map.value=v.map,t(v.map,y.mapTransform)),v.alphaMap&&(y.alphaMap.value=v.alphaMap,t(v.alphaMap,y.alphaMapTransform)),v.alphaTest>0&&(y.alphaTest.value=v.alphaTest)}function p(y,v){y.specular.value.copy(v.specular),y.shininess.value=Math.max(v.shininess,1e-4)}function f(y,v){v.gradientMap&&(y.gradientMap.value=v.gradientMap)}function m(y,v){y.metalness.value=v.metalness,v.metalnessMap&&(y.metalnessMap.value=v.metalnessMap,t(v.metalnessMap,y.metalnessMapTransform)),y.roughness.value=v.roughness,v.roughnessMap&&(y.roughnessMap.value=v.roughnessMap,t(v.roughnessMap,y.roughnessMapTransform)),v.envMap&&(y.envMapIntensity.value=v.envMapIntensity)}function g(y,v,T){y.ior.value=v.ior,v.sheen>0&&(y.sheenColor.value.copy(v.sheenColor).multiplyScalar(v.sheen),y.sheenRoughness.value=v.sheenRoughness,v.sheenColorMap&&(y.sheenColorMap.value=v.sheenColorMap,t(v.sheenColorMap,y.sheenColorMapTransform)),v.sheenRoughnessMap&&(y.sheenRoughnessMap.value=v.sheenRoughnessMap,t(v.sheenRoughnessMap,y.sheenRoughnessMapTransform))),v.clearcoat>0&&(y.clearcoat.value=v.clearcoat,y.clearcoatRoughness.value=v.clearcoatRoughness,v.clearcoatMap&&(y.clearcoatMap.value=v.clearcoatMap,t(v.clearcoatMap,y.clearcoatMapTransform)),v.clearcoatRoughnessMap&&(y.clearcoatRoughnessMap.value=v.clearcoatRoughnessMap,t(v.clearcoatRoughnessMap,y.clearcoatRoughnessMapTransform)),v.clearcoatNormalMap&&(y.clearcoatNormalMap.value=v.clearcoatNormalMap,t(v.clearcoatNormalMap,y.clearcoatNormalMapTransform),y.clearcoatNormalScale.value.copy(v.clearcoatNormalScale),v.side===cn&&y.clearcoatNormalScale.value.negate())),v.dispersion>0&&(y.dispersion.value=v.dispersion),v.iridescence>0&&(y.iridescence.value=v.iridescence,y.iridescenceIOR.value=v.iridescenceIOR,y.iridescenceThicknessMinimum.value=v.iridescenceThicknessRange[0],y.iridescenceThicknessMaximum.value=v.iridescenceThicknessRange[1],v.iridescenceMap&&(y.iridescenceMap.value=v.iridescenceMap,t(v.iridescenceMap,y.iridescenceMapTransform)),v.iridescenceThicknessMap&&(y.iridescenceThicknessMap.value=v.iridescenceThicknessMap,t(v.iridescenceThicknessMap,y.iridescenceThicknessMapTransform))),v.transmission>0&&(y.transmission.value=v.transmission,y.transmissionSamplerMap.value=T.texture,y.transmissionSamplerSize.value.set(T.width,T.height),v.transmissionMap&&(y.transmissionMap.value=v.transmissionMap,t(v.transmissionMap,y.transmissionMapTransform)),y.thickness.value=v.thickness,v.thicknessMap&&(y.thicknessMap.value=v.thicknessMap,t(v.thicknessMap,y.thicknessMapTransform)),y.attenuationDistance.value=v.attenuationDistance,y.attenuationColor.value.copy(v.attenuationColor)),v.anisotropy>0&&(y.anisotropyVector.value.set(v.anisotropy*Math.cos(v.anisotropyRotation),v.anisotropy*Math.sin(v.anisotropyRotation)),v.anisotropyMap&&(y.anisotropyMap.value=v.anisotropyMap,t(v.anisotropyMap,y.anisotropyMapTransform))),y.specularIntensity.value=v.specularIntensity,y.specularColor.value.copy(v.specularColor),v.specularColorMap&&(y.specularColorMap.value=v.specularColorMap,t(v.specularColorMap,y.specularColorMapTransform)),v.specularIntensityMap&&(y.specularIntensityMap.value=v.specularIntensityMap,t(v.specularIntensityMap,y.specularIntensityMapTransform))}function x(y,v){v.matcap&&(y.matcap.value=v.matcap)}function b(y,v){let T=e.get(v).light;y.referencePosition.value.setFromMatrixPosition(T.matrixWorld),y.nearDistance.value=T.shadow.camera.near,y.farDistance.value=T.shadow.camera.far}return{refreshFogUniforms:n,refreshMaterialUniforms:r}}function fw(i,e,t,n){let r={},s={},c=[],l=i.getParameter(i.MAX_UNIFORM_BUFFER_BINDINGS);function u(T,w){let M=w.program;n.uniformBlockBinding(T,M)}function h(T,w){let M=r[T.id];M===void 0&&(x(T),M=p(T),r[T.id]=M,T.addEventListener("dispose",y));let R=w.program;n.updateUBOMapping(T,R);let C=e.render.frame;s[T.id]!==C&&(m(T),s[T.id]=C)}function p(T){let w=f();T.__bindingPointIndex=w;let M=i.createBuffer(),R=T.__size,C=T.usage;return i.bindBuffer(i.UNIFORM_BUFFER,M),i.bufferData(i.UNIFORM_BUFFER,R,C),i.bindBuffer(i.UNIFORM_BUFFER,null),i.bindBufferBase(i.UNIFORM_BUFFER,w,M),M}function f(){for(let T=0;T<l;T++)if(c.indexOf(T)===-1)return c.push(T),T;return console.error("THREE.WebGLRenderer: Maximum number of simultaneously usable uniforms groups reached."),0}function m(T){let w=r[T.id],M=T.uniforms,R=T.__cache;i.bindBuffer(i.UNIFORM_BUFFER,w);for(let C=0,O=M.length;C<O;C++){let F=Array.isArray(M[C])?M[C]:[M[C]];for(let P=0,A=F.length;P<A;P++){let B=F[P];if(g(B,C,P,R)===!0){let U=B.__offset,H=Array.isArray(B.value)?B.value:[B.value],W=0;for(let Y=0;Y<H.length;Y++){let q=H[Y],$=b(q);typeof q=="number"||typeof q=="boolean"?(B.__data[0]=q,i.bufferSubData(i.UNIFORM_BUFFER,U+W,B.__data)):q.isMatrix3?(B.__data[0]=q.elements[0],B.__data[1]=q.elements[1],B.__data[2]=q.elements[2],B.__data[3]=0,B.__data[4]=q.elements[3],B.__data[5]=q.elements[4],B.__data[6]=q.elements[5],B.__data[7]=0,B.__data[8]=q.elements[6],B.__data[9]=q.elements[7],B.__data[10]=q.elements[8],B.__data[11]=0):(q.toArray(B.__data,W),W+=$.storage/Float32Array.BYTES_PER_ELEMENT)}i.bufferSubData(i.UNIFORM_BUFFER,U,B.__data)}}}i.bindBuffer(i.UNIFORM_BUFFER,null)}function g(T,w,M,R){let C=T.value,O=w+"_"+M;if(R[O]===void 0)return typeof C=="number"||typeof C=="boolean"?R[O]=C:R[O]=C.clone(),!0;{let F=R[O];if(typeof C=="number"||typeof C=="boolean"){if(F!==C)return R[O]=C,!0}else if(F.equals(C)===!1)return F.copy(C),!0}return!1}function x(T){let w=T.uniforms,M=0,R=16;for(let O=0,F=w.length;O<F;O++){let P=Array.isArray(w[O])?w[O]:[w[O]];for(let A=0,B=P.length;A<B;A++){let U=P[A],H=Array.isArray(U.value)?U.value:[U.value];for(let W=0,Y=H.length;W<Y;W++){let q=H[W],$=b(q),G=M%R,j=G%$.boundary,ie=G+j;M+=j,ie!==0&&R-ie<$.storage&&(M+=R-ie),U.__data=new Float32Array($.storage/Float32Array.BYTES_PER_ELEMENT),U.__offset=M,M+=$.storage}}}let C=M%R;return C>0&&(M+=R-C),T.__size=M,T.__cache={},this}function b(T){let w={boundary:0,storage:0};return typeof T=="number"||typeof T=="boolean"?(w.boundary=4,w.storage=4):T.isVector2?(w.boundary=8,w.storage=8):T.isVector3||T.isColor?(w.boundary=16,w.storage=12):T.isVector4?(w.boundary=16,w.storage=16):T.isMatrix3?(w.boundary=48,w.storage=48):T.isMatrix4?(w.boundary=64,w.storage=64):T.isTexture?console.warn("THREE.WebGLRenderer: Texture samplers can not be part of an uniforms group."):console.warn("THREE.WebGLRenderer: Unsupported uniform value type.",T),w}function y(T){let w=T.target;w.removeEventListener("dispose",y);let M=c.indexOf(w.__bindingPointIndex);c.splice(M,1),i.deleteBuffer(r[w.id]),delete r[w.id],delete s[w.id]}function v(){for(let T in r)i.deleteBuffer(r[T]);c=[],r={},s={}}return{bind:u,update:h,dispose:v}}var Dm=class{constructor(e={}){let{canvas:t=rm(),context:n=null,depth:r=!0,stencil:s=!1,alpha:c=!1,antialias:l=!1,premultipliedAlpha:u=!0,preserveDrawingBuffer:h=!1,powerPreference:p="default",failIfMajorPerformanceCaveat:f=!1,reversedDepthBuffer:m=!1}=e;this.isWebGLRenderer=!0;let g;if(n!==null){if(typeof WebGLRenderingContext<"u"&&n instanceof WebGLRenderingContext)throw new Error("THREE.WebGLRenderer: WebGL 1 is not supported since r163.");g=n.getContextAttributes().alpha}else g=c;let x=new Uint32Array(4),b=new Int32Array(4),y=null,v=null,T=[],w=[];this.domElement=t,this.debug={checkShaderErrors:!0,onShaderError:null},this.autoClear=!0,this.autoClearColor=!0,this.autoClearDepth=!0,this.autoClearStencil=!0,this.sortObjects=!0,this.clippingPlanes=[],this.localClippingEnabled=!1,this.toneMapping=sr,this.toneMappingExposure=1,this.transmissionResolutionScale=1;let M=this,R=!1;this._outputColorSpace=xn;let C=0,O=0,F=null,P=-1,A=null,B=new Pt,U=new Pt,H=null,W=new Je(0),Y=0,q=t.width,$=t.height,G=1,j=null,ie=null,ge=new Pt(0,0,q,$),De=new Pt(0,0,q,$),$e=!1,at=new Hs,rt=!1,le=!1,ce=new Dt,be=new K,We=new Pt,Ce={background:null,fog:null,environment:null,overrideMaterial:null,isScene:!0},de=!1;function Pe(){return F===null?G:1}let X=n;function st(k,Q){return t.getContext(k,Q)}try{let k={alpha:!0,depth:r,stencil:s,antialias:l,premultipliedAlpha:u,preserveDrawingBuffer:h,powerPreference:p,failIfMajorPerformanceCaveat:f};if("setAttribute"in t&&t.setAttribute("data-engine",`three.js r${"180"}`),t.addEventListener("webglcontextlost",Re,!1),t.addEventListener("webglcontextrestored",Ve,!1),t.addEventListener("webglcontextcreationerror",Me,!1),X===null){let Q="webgl2";if(X=st(Q,k),X===null)throw st(Q)?new Error("Error creating WebGL context with your selected attributes."):new Error("Error creating WebGL context.")}}catch(k){throw console.error("THREE.WebGLRenderer: "+k.message),k}let He,je,Be,Ct,ke,ht,Vt,Rt,V,N,re,me,ye,oe,Oe,Ae,qe,Ye,Te,Ue,it,Ze,Fe,ct;function Z(){He=new Pb(X),He.init(),Ze=new aw(X,He),je=new Mb(X,He,e,Ze),Be=new sw(X,He),je.reversedDepthBuffer&&m&&Be.buffers.depth.setReversed(!0),Ct=new Fb(X),ke=new qM,ht=new ow(X,He,Be,ke,je,Ze,Ct),Vt=new Eb(M),Rt=new Rb(M),V=new Bx(X),Fe=new Sb(X,V),N=new Ib(X,V,Ct,Fe),re=new Ub(X,N,V,Ct),Te=new Lb(X,je,ht),Ae=new wb(ke),me=new XM(M,Vt,Rt,He,je,Fe,Ae),ye=new uw(M,ke),oe=new YM,Oe=new ew(He),Ye=new xb(M,Vt,Rt,Be,re,g,u),qe=new iw(M,re,je),ct=new fw(X,Ct,je,Be),Ue=new bb(X,He,Ct),it=new Db(X,He,Ct),Ct.programs=me.programs,M.capabilities=je,M.extensions=He,M.properties=ke,M.renderLists=oe,M.shadowMap=qe,M.state=Be,M.info=Ct}Z();let Ee=new Qu(M,X);this.xr=Ee,this.getContext=function(){return X},this.getContextAttributes=function(){return X.getContextAttributes()},this.forceContextLoss=function(){let k=He.get("WEBGL_lose_context");k&&k.loseContext()},this.forceContextRestore=function(){let k=He.get("WEBGL_lose_context");k&&k.restoreContext()},this.getPixelRatio=function(){return G},this.setPixelRatio=function(k){k!==void 0&&(G=k,this.setSize(q,$,!1))},this.getSize=function(k){return k.set(q,$)},this.setSize=function(k,Q,ae=!0){if(Ee.isPresenting){console.warn("THREE.WebGLRenderer: Can't change size while VR device is presenting.");return}q=k,$=Q,t.width=Math.floor(k*G),t.height=Math.floor(Q*G),ae===!0&&(t.style.width=k+"px",t.style.height=Q+"px"),this.setViewport(0,0,k,Q)},this.getDrawingBufferSize=function(k){return k.set(q*G,$*G).floor()},this.setDrawingBufferSize=function(k,Q,ae){q=k,$=Q,G=ae,t.width=Math.floor(k*ae),t.height=Math.floor(Q*ae),this.setViewport(0,0,k,Q)},this.getCurrentViewport=function(k){return k.copy(B)},this.getViewport=function(k){return k.copy(ge)},this.setViewport=function(k,Q,ae,te){k.isVector4?ge.set(k.x,k.y,k.z,k.w):ge.set(k,Q,ae,te),Be.viewport(B.copy(ge).multiplyScalar(G).round())},this.getScissor=function(k){return k.copy(De)},this.setScissor=function(k,Q,ae,te){k.isVector4?De.set(k.x,k.y,k.z,k.w):De.set(k,Q,ae,te),Be.scissor(U.copy(De).multiplyScalar(G).round())},this.getScissorTest=function(){return $e},this.setScissorTest=function(k){Be.setScissorTest($e=k)},this.setOpaqueSort=function(k){j=k},this.setTransparentSort=function(k){ie=k},this.getClearColor=function(k){return k.copy(Ye.getClearColor())},this.setClearColor=function(){Ye.setClearColor(...arguments)},this.getClearAlpha=function(){return Ye.getClearAlpha()},this.setClearAlpha=function(){Ye.setClearAlpha(...arguments)},this.clear=function(k=!0,Q=!0,ae=!0){let te=0;if(k){let ee=!1;if(F!==null){let we=F.texture.format;ee=we===nl||we===tl||we===el}if(ee){let we=F.texture.type,Ie=we===pi||we===Tr||we===Ws||we===qs||we===jc||we===Kc,Ge=Ye.getClearColor(),Ne=Ye.getClearAlpha(),tt=Ge.r,nt=Ge.g,Ke=Ge.b;Ie?(x[0]=tt,x[1]=nt,x[2]=Ke,x[3]=Ne,X.clearBufferuiv(X.COLOR,0,x)):(b[0]=tt,b[1]=nt,b[2]=Ke,b[3]=Ne,X.clearBufferiv(X.COLOR,0,b))}else te|=X.COLOR_BUFFER_BIT}Q&&(te|=X.DEPTH_BUFFER_BIT),ae&&(te|=X.STENCIL_BUFFER_BIT,this.state.buffers.stencil.setMask(4294967295)),X.clear(te)},this.clearColor=function(){this.clear(!0,!1,!1)},this.clearDepth=function(){this.clear(!1,!0,!1)},this.clearStencil=function(){this.clear(!1,!1,!0)},this.dispose=function(){t.removeEventListener("webglcontextlost",Re,!1),t.removeEventListener("webglcontextrestored",Ve,!1),t.removeEventListener("webglcontextcreationerror",Me,!1),Ye.dispose(),oe.dispose(),Oe.dispose(),ke.dispose(),Vt.dispose(),Rt.dispose(),re.dispose(),Fe.dispose(),ct.dispose(),me.dispose(),Ee.dispose(),Ee.removeEventListener("sessionstart",Qt),Ee.removeEventListener("sessionend",Hn),Vi.stop()};function Re(k){k.preventDefault(),console.log("THREE.WebGLRenderer: Context Lost."),R=!0}function Ve(){console.log("THREE.WebGLRenderer: Context Restored."),R=!1;let k=Ct.autoReset,Q=qe.enabled,ae=qe.autoUpdate,te=qe.needsUpdate,ee=qe.type;Z(),Ct.autoReset=k,qe.enabled=Q,qe.autoUpdate=ae,qe.needsUpdate=te,qe.type=ee}function Me(k){console.error("THREE.WebGLRenderer: A WebGL context could not be created. Reason: ",k.statusMessage)}function _e(k){let Q=k.target;Q.removeEventListener("dispose",_e),ze(Q)}function ze(k){se(k),ke.remove(k)}function se(k){let Q=ke.get(k).programs;Q!==void 0&&(Q.forEach(function(ae){me.releaseProgram(ae)}),k.isShaderMaterial&&me.releaseShaderCache(k))}this.renderBufferDirect=function(k,Q,ae,te,ee,we){Q===null&&(Q=Ce);let Ie=ee.isMesh&&ee.matrixWorld.determinant()<0,Ge=no(k,Q,ae,te,ee);Be.setMaterial(te,Ie);let Ne=ae.index,tt=1;if(te.wireframe===!0){if(Ne=N.getWireframeAttribute(ae),Ne===void 0)return;tt=2}let nt=ae.drawRange,Ke=ae.attributes.position,ot=nt.start*tt,Et=(nt.start+nt.count)*tt;we!==null&&(ot=Math.max(ot,we.start*tt),Et=Math.min(Et,(we.start+we.count)*tt)),Ne!==null?(ot=Math.max(ot,0),Et=Math.min(Et,Ne.count)):Ke!=null&&(ot=Math.max(ot,0),Et=Math.min(Et,Ke.count));let Xe=Et-ot;if(Xe<0||Xe===1/0)return;Fe.setup(ee,te,Ge,ae,Ne);let Ft,At=Ue;if(Ne!==null&&(Ft=V.get(Ne),At=it,At.setIndex(Ft)),ee.isMesh)te.wireframe===!0?(Be.setLineWidth(te.wireframeLinewidth*Pe()),At.setMode(X.LINES)):At.setMode(X.TRIANGLES);else if(ee.isLine){let et=te.linewidth;et===void 0&&(et=1),Be.setLineWidth(et*Pe()),ee.isLineSegments?At.setMode(X.LINES):ee.isLineLoop?At.setMode(X.LINE_LOOP):At.setMode(X.LINE_STRIP)}else ee.isPoints?At.setMode(X.POINTS):ee.isSprite&&At.setMode(X.TRIANGLES);if(ee.isBatchedMesh)if(ee._multiDrawInstances!==null)ks("THREE.WebGLRenderer: renderMultiDrawInstances has been deprecated and will be removed in r184. Append to renderMultiDraw arguments and use indirection."),At.renderMultiDrawInstances(ee._multiDrawStarts,ee._multiDrawCounts,ee._multiDrawCount,ee._multiDrawInstances);else if(He.get("WEBGL_multi_draw"))At.renderMultiDraw(ee._multiDrawStarts,ee._multiDrawCounts,ee._multiDrawCount);else{let et=ee._multiDrawStarts,Lt=ee._multiDrawCounts,bt=ee._multiDrawCount,ln=Ne?V.get(Ne).bytesPerElement:1,hr=ke.get(te).currentProgram.getUniforms();for(let en=0;en<bt;en++)hr.setValue(X,"_gl_DrawID",en),At.render(et[en]/ln,Lt[en])}else if(ee.isInstancedMesh)At.renderInstances(ot,Xe,ee.count);else if(ae.isInstancedBufferGeometry){let et=ae._maxInstanceCount!==void 0?ae._maxInstanceCount:1/0,Lt=Math.min(ae.instanceCount,et);At.renderInstances(ot,Xe,Lt)}else At.render(ot,Xe)};function ue(k,Q,ae){k.transparent===!0&&k.side===wn&&k.forceSinglePass===!1?(k.side=cn,k.needsUpdate=!0,as(k,Q,ae),k.side=hi,k.needsUpdate=!0,as(k,Q,ae),k.side=wn):as(k,Q,ae)}this.compile=function(k,Q,ae=null){ae===null&&(ae=k),v=Oe.get(ae),v.init(Q),w.push(v),ae.traverseVisible(function(ee){ee.isLight&&ee.layers.test(Q.layers)&&(v.pushLight(ee),ee.castShadow&&v.pushShadow(ee))}),k!==ae&&k.traverseVisible(function(ee){ee.isLight&&ee.layers.test(Q.layers)&&(v.pushLight(ee),ee.castShadow&&v.pushShadow(ee))}),v.setupLights();let te=new Set;return k.traverse(function(ee){if(!(ee.isMesh||ee.isPoints||ee.isLine||ee.isSprite))return;let we=ee.material;if(we)if(Array.isArray(we))for(let Ie=0;Ie<we.length;Ie++){let Ge=we[Ie];ue(Ge,ae,ee),te.add(Ge)}else ue(we,ae,ee),te.add(we)}),v=w.pop(),te},this.compileAsync=function(k,Q,ae=null){let te=this.compile(k,Q,ae);return new Promise(ee=>{function we(){if(te.forEach(function(Ie){ke.get(Ie).currentProgram.isReady()&&te.delete(Ie)}),te.size===0){ee(k);return}setTimeout(we,10)}He.get("KHR_parallel_shader_compile")!==null?we():setTimeout(we,10)})};let mt=null;function Vn(k){mt&&mt(k)}function Qt(){Vi.stop()}function Hn(){Vi.start()}let Vi=new Fm;Vi.setAnimationLoop(Vn),typeof self<"u"&&Vi.setContext(self),this.setAnimationLoop=function(k){mt=k,Ee.setAnimationLoop(k),k===null?Vi.stop():Vi.start()},Ee.addEventListener("sessionstart",Qt),Ee.addEventListener("sessionend",Hn),this.render=function(k,Q){if(Q!==void 0&&Q.isCamera!==!0){console.error("THREE.WebGLRenderer.render: camera is not an instance of THREE.Camera.");return}if(R===!0)return;if(k.matrixWorldAutoUpdate===!0&&k.updateMatrixWorld(),Q.parent===null&&Q.matrixWorldAutoUpdate===!0&&Q.updateMatrixWorld(),Ee.enabled===!0&&Ee.isPresenting===!0&&(Ee.cameraAutoUpdate===!0&&Ee.updateCamera(Q),Q=Ee.getCamera()),k.isScene===!0&&k.onBeforeRender(M,k,Q,F),v=Oe.get(k,w.length),v.init(Q),w.push(v),ce.multiplyMatrices(Q.projectionMatrix,Q.matrixWorldInverse),at.setFromProjectionMatrix(ce,ci,Q.reversedDepth),le=this.localClippingEnabled,rt=Ae.init(this.clippingPlanes,le),y=oe.get(k,T.length),y.init(),T.push(y),Ee.enabled===!0&&Ee.isPresenting===!0){let we=M.xr.getDepthSensingMesh();we!==null&&In(we,Q,-1/0,M.sortObjects)}In(k,Q,0,M.sortObjects),y.finish(),M.sortObjects===!0&&y.sort(j,ie),de=Ee.enabled===!1||Ee.isPresenting===!1||Ee.hasDepthSensing()===!1,de&&Ye.addToRenderList(y,k),this.info.render.frame++,rt===!0&&Ae.beginShadows();let ae=v.state.shadowsArray;qe.render(ae,k,Q),rt===!0&&Ae.endShadows(),this.info.autoReset===!0&&this.info.reset();let te=y.opaque,ee=y.transmissive;if(v.setupLights(),Q.isArrayCamera){let we=Q.cameras;if(ee.length>0)for(let Ie=0,Ge=we.length;Ie<Ge;Ie++){let Ne=we[Ie];da(te,ee,k,Ne)}de&&Ye.render(k);for(let Ie=0,Ge=we.length;Ie<Ge;Ie++){let Ne=we[Ie];Rr(y,k,Ne,Ne.viewport)}}else ee.length>0&&da(te,ee,k,Q),de&&Ye.render(k),Rr(y,k,Q);F!==null&&O===0&&(ht.updateMultisampleRenderTarget(F),ht.updateRenderTargetMipmap(F)),k.isScene===!0&&k.onAfterRender(M,k,Q),Fe.resetDefaultState(),P=-1,A=null,w.pop(),w.length>0?(v=w[w.length-1],rt===!0&&Ae.setGlobalState(M.clippingPlanes,v.state.camera)):v=null,T.pop(),T.length>0?y=T[T.length-1]:y=null};function In(k,Q,ae,te){if(k.visible===!1)return;if(k.layers.test(Q.layers)){if(k.isGroup)ae=k.renderOrder;else if(k.isLOD)k.autoUpdate===!0&&k.update(Q);else if(k.isLight)v.pushLight(k),k.castShadow&&v.pushShadow(k);else if(k.isSprite){if(!k.frustumCulled||at.intersectsSprite(k)){te&&We.setFromMatrixPosition(k.matrixWorld).applyMatrix4(ce);let Ie=re.update(k),Ge=k.material;Ge.visible&&y.push(k,Ie,Ge,ae,We.z,null)}}else if((k.isMesh||k.isLine||k.isPoints)&&(!k.frustumCulled||at.intersectsObject(k))){let Ie=re.update(k),Ge=k.material;if(te&&(k.boundingSphere!==void 0?(k.boundingSphere===null&&k.computeBoundingSphere(),We.copy(k.boundingSphere.center)):(Ie.boundingSphere===null&&Ie.computeBoundingSphere(),We.copy(Ie.boundingSphere.center)),We.applyMatrix4(k.matrixWorld).applyMatrix4(ce)),Array.isArray(Ge)){let Ne=Ie.groups;for(let tt=0,nt=Ne.length;tt<nt;tt++){let Ke=Ne[tt],ot=Ge[Ke.materialIndex];ot&&ot.visible&&y.push(k,Ie,ot,ae,We.z,Ke)}}else Ge.visible&&y.push(k,Ie,Ge,ae,We.z,null)}}let we=k.children;for(let Ie=0,Ge=we.length;Ie<Ge;Ie++)In(we[Ie],Q,ae,te)}function Rr(k,Q,ae,te){let ee=k.opaque,we=k.transmissive,Ie=k.transparent;v.setupLightsView(ae),rt===!0&&Ae.setGlobalState(M.clippingPlanes,ae),te&&Be.viewport(B.copy(te)),ee.length>0&&os(ee,Q,ae),we.length>0&&os(we,Q,ae),Ie.length>0&&os(Ie,Q,ae),Be.buffers.depth.setTest(!0),Be.buffers.depth.setMask(!0),Be.buffers.color.setMask(!0),Be.setPolygonOffset(!1)}function da(k,Q,ae,te){if((ae.isScene===!0?ae.overrideMaterial:null)!==null)return;v.state.transmissionRenderTarget[te.id]===void 0&&(v.state.transmissionRenderTarget[te.id]=new Li(1,1,{generateMipmaps:!0,type:He.has("EXT_color_buffer_half_float")||He.has("EXT_color_buffer_float")?Xs:pi,minFilter:ki,samples:4,stencilBuffer:s,resolveDepthBuffer:!1,resolveStencilBuffer:!1,colorSpace:wt.workingColorSpace}));let we=v.state.transmissionRenderTarget[te.id],Ie=te.viewport||B;we.setSize(Ie.z*M.transmissionResolutionScale,Ie.w*M.transmissionResolutionScale);let Ge=M.getRenderTarget(),Ne=M.getActiveCubeFace(),tt=M.getActiveMipmapLevel();M.setRenderTarget(we),M.getClearColor(W),Y=M.getClearAlpha(),Y<1&&M.setClearColor(16777215,.5),M.clear(),de&&Ye.render(ae);let nt=M.toneMapping;M.toneMapping=sr;let Ke=te.viewport;if(te.viewport!==void 0&&(te.viewport=void 0),v.setupLightsView(te),rt===!0&&Ae.setGlobalState(M.clippingPlanes,te),os(k,ae,te),ht.updateMultisampleRenderTarget(we),ht.updateRenderTargetMipmap(we),He.has("WEBGL_multisampled_render_to_texture")===!1){let ot=!1;for(let Et=0,Xe=Q.length;Et<Xe;Et++){let Ft=Q[Et],At=Ft.object,et=Ft.geometry,Lt=Ft.material,bt=Ft.group;if(Lt.side===wn&&At.layers.test(te.layers)){let ln=Lt.side;Lt.side=cn,Lt.needsUpdate=!0,Gn(At,ae,te,et,Lt,bt),Lt.side=ln,Lt.needsUpdate=!0,ot=!0}}ot===!0&&(ht.updateMultisampleRenderTarget(we),ht.updateRenderTargetMipmap(we))}M.setRenderTarget(Ge,Ne,tt),M.setClearColor(W,Y),Ke!==void 0&&(te.viewport=Ke),M.toneMapping=nt}function os(k,Q,ae){let te=Q.isScene===!0?Q.overrideMaterial:null;for(let ee=0,we=k.length;ee<we;ee++){let Ie=k[ee],Ge=Ie.object,Ne=Ie.geometry,tt=Ie.group,nt=Ie.material;nt.allowOverride===!0&&te!==null&&(nt=te),Ge.layers.test(ae.layers)&&Gn(Ge,Q,ae,Ne,nt,tt)}}function Gn(k,Q,ae,te,ee,we){k.onBeforeRender(M,Q,ae,te,ee,we),k.modelViewMatrix.multiplyMatrices(ae.matrixWorldInverse,k.matrixWorld),k.normalMatrix.getNormalMatrix(k.modelViewMatrix),ee.onBeforeRender(M,Q,ae,te,k,we),ee.transparent===!0&&ee.side===wn&&ee.forceSinglePass===!1?(ee.side=cn,ee.needsUpdate=!0,M.renderBufferDirect(ae,Q,te,ee,k,we),ee.side=hi,ee.needsUpdate=!0,M.renderBufferDirect(ae,Q,te,ee,k,we),ee.side=wn):M.renderBufferDirect(ae,Q,te,ee,k,we),k.onAfterRender(M,Q,ae,te,ee,we)}function as(k,Q,ae){Q.isScene!==!0&&(Q=Ce);let te=ke.get(k),ee=v.state.lights,we=v.state.shadowsArray,Ie=ee.state.version,Ge=me.getParameters(k,ee.state,we,Q,ae),Ne=me.getProgramCacheKey(Ge),tt=te.programs;te.environment=k.isMeshStandardMaterial?Q.environment:null,te.fog=Q.fog,te.envMap=(k.isMeshStandardMaterial?Rt:Vt).get(k.envMap||te.environment),te.envMapRotation=te.environment!==null&&k.envMap===null?Q.environmentRotation:k.envMapRotation,tt===void 0&&(k.addEventListener("dispose",_e),tt=new Map,te.programs=tt);let nt=tt.get(Ne);if(nt!==void 0){if(te.currentProgram===nt&&te.lightsStateVersion===Ie)return Ir(k,Ge),nt}else Ge.uniforms=me.getUniforms(k),k.onBeforeCompile(Ge,M),nt=me.acquireProgram(Ge,Ne),tt.set(Ne,nt),te.uniforms=Ge.uniforms;let Ke=te.uniforms;return(!k.isShaderMaterial&&!k.isRawShaderMaterial||k.clipping===!0)&&(Ke.clippingPlanes=Ae.uniform),Ir(k,Ge),te.needsLights=ql(k),te.lightsStateVersion=Ie,te.needsLights&&(Ke.ambientLightColor.value=ee.state.ambient,Ke.lightProbe.value=ee.state.probe,Ke.directionalLights.value=ee.state.directional,Ke.directionalLightShadows.value=ee.state.directionalShadow,Ke.spotLights.value=ee.state.spot,Ke.spotLightShadows.value=ee.state.spotShadow,Ke.rectAreaLights.value=ee.state.rectArea,Ke.ltc_1.value=ee.state.rectAreaLTC1,Ke.ltc_2.value=ee.state.rectAreaLTC2,Ke.pointLights.value=ee.state.point,Ke.pointLightShadows.value=ee.state.pointShadow,Ke.hemisphereLights.value=ee.state.hemi,Ke.directionalShadowMap.value=ee.state.directionalShadowMap,Ke.directionalShadowMatrix.value=ee.state.directionalShadowMatrix,Ke.spotShadowMap.value=ee.state.spotShadowMap,Ke.spotLightMatrix.value=ee.state.spotLightMatrix,Ke.spotLightMap.value=ee.state.spotLightMap,Ke.pointShadowMap.value=ee.state.pointShadowMap,Ke.pointShadowMatrix.value=ee.state.pointShadowMatrix),te.currentProgram=nt,te.uniformsList=null,nt}function Pr(k){if(k.uniformsList===null){let Q=k.currentProgram.getUniforms();k.uniformsList=Js.seqWithValue(Q.seq,k.uniforms)}return k.uniformsList}function Ir(k,Q){let ae=ke.get(k);ae.outputColorSpace=Q.outputColorSpace,ae.batching=Q.batching,ae.batchingColor=Q.batchingColor,ae.instancing=Q.instancing,ae.instancingColor=Q.instancingColor,ae.instancingMorph=Q.instancingMorph,ae.skinning=Q.skinning,ae.morphTargets=Q.morphTargets,ae.morphNormals=Q.morphNormals,ae.morphColors=Q.morphColors,ae.morphTargetsCount=Q.morphTargetsCount,ae.numClippingPlanes=Q.numClippingPlanes,ae.numIntersection=Q.numClipIntersection,ae.vertexAlphas=Q.vertexAlphas,ae.vertexTangents=Q.vertexTangents,ae.toneMapping=Q.toneMapping}function no(k,Q,ae,te,ee){Q.isScene!==!0&&(Q=Ce),ht.resetTextureUnits();let we=Q.fog,Ie=te.isMeshStandardMaterial?Q.environment:null,Ge=F===null?M.outputColorSpace:F.isXRRenderTarget===!0?F.texture.colorSpace:Yr,Ne=(te.isMeshStandardMaterial?Rt:Vt).get(te.envMap||Ie),tt=te.vertexColors===!0&&!!ae.attributes.color&&ae.attributes.color.itemSize===4,nt=!!ae.attributes.tangent&&(!!te.normalMap||te.anisotropy>0),Ke=!!ae.morphAttributes.position,ot=!!ae.morphAttributes.normal,Et=!!ae.morphAttributes.color,Xe=sr;te.toneMapped&&(F===null||F.isXRRenderTarget===!0)&&(Xe=M.toneMapping);let Ft=ae.morphAttributes.position||ae.morphAttributes.normal||ae.morphAttributes.color,At=Ft!==void 0?Ft.length:0,et=ke.get(te),Lt=v.state.lights;if(rt===!0&&(le===!0||k!==A)){let tn=k===A&&te.id===P;Ae.setState(te,k,tn)}let bt=!1;te.version===et.__version?(et.needsLights&&et.lightsStateVersion!==Lt.state.version||et.outputColorSpace!==Ge||ee.isBatchedMesh&&et.batching===!1||!ee.isBatchedMesh&&et.batching===!0||ee.isBatchedMesh&&et.batchingColor===!0&&ee.colorTexture===null||ee.isBatchedMesh&&et.batchingColor===!1&&ee.colorTexture!==null||ee.isInstancedMesh&&et.instancing===!1||!ee.isInstancedMesh&&et.instancing===!0||ee.isSkinnedMesh&&et.skinning===!1||!ee.isSkinnedMesh&&et.skinning===!0||ee.isInstancedMesh&&et.instancingColor===!0&&ee.instanceColor===null||ee.isInstancedMesh&&et.instancingColor===!1&&ee.instanceColor!==null||ee.isInstancedMesh&&et.instancingMorph===!0&&ee.morphTexture===null||ee.isInstancedMesh&&et.instancingMorph===!1&&ee.morphTexture!==null||et.envMap!==Ne||te.fog===!0&&et.fog!==we||et.numClippingPlanes!==void 0&&(et.numClippingPlanes!==Ae.numPlanes||et.numIntersection!==Ae.numIntersection)||et.vertexAlphas!==tt||et.vertexTangents!==nt||et.morphTargets!==Ke||et.morphNormals!==ot||et.morphColors!==Et||et.toneMapping!==Xe||et.morphTargetsCount!==At)&&(bt=!0):(bt=!0,et.__version=te.version);let ln=et.currentProgram;bt===!0&&(ln=as(te,Q,ee));let hr=!1,en=!1,Dr=!1,Ut=ln.getUniforms(),I=et.uniforms;if(Be.useProgram(ln.program)&&(hr=!0,en=!0,Dr=!0),te.id!==P&&(P=te.id,en=!0),hr||A!==k){Be.buffers.depth.getReversed()&&k.reversedDepth!==!0&&(k._reversedDepth=!0,k.updateProjectionMatrix()),Ut.setValue(X,"projectionMatrix",k.projectionMatrix),Ut.setValue(X,"viewMatrix",k.matrixWorldInverse);let Wt=Ut.map.cameraPosition;Wt!==void 0&&Wt.setValue(X,be.setFromMatrixPosition(k.matrixWorld)),je.logarithmicDepthBuffer&&Ut.setValue(X,"logDepthBufFC",2/(Math.log(k.far+1)/Math.LN2)),(te.isMeshPhongMaterial||te.isMeshToonMaterial||te.isMeshLambertMaterial||te.isMeshBasicMaterial||te.isMeshStandardMaterial||te.isShaderMaterial)&&Ut.setValue(X,"isOrthographic",k.isOrthographicCamera===!0),A!==k&&(A=k,en=!0,Dr=!0)}if(ee.isSkinnedMesh){Ut.setOptional(X,ee,"bindMatrix"),Ut.setOptional(X,ee,"bindMatrixInverse");let tn=ee.skeleton;tn&&(tn.boneTexture===null&&tn.computeBoneTexture(),Ut.setValue(X,"boneTexture",tn.boneTexture,ht))}ee.isBatchedMesh&&(Ut.setOptional(X,ee,"batchingTexture"),Ut.setValue(X,"batchingTexture",ee._matricesTexture,ht),Ut.setOptional(X,ee,"batchingIdTexture"),Ut.setValue(X,"batchingIdTexture",ee._indirectTexture,ht),Ut.setOptional(X,ee,"batchingColorTexture"),ee._colorsTexture!==null&&Ut.setValue(X,"batchingColorTexture",ee._colorsTexture,ht));let vt=ae.morphAttributes;if((vt.position!==void 0||vt.normal!==void 0||vt.color!==void 0)&&Te.update(ee,ae,ln),(en||et.receiveShadow!==ee.receiveShadow)&&(et.receiveShadow=ee.receiveShadow,Ut.setValue(X,"receiveShadow",ee.receiveShadow)),te.isMeshGouraudMaterial&&te.envMap!==null&&(I.envMap.value=Ne,I.flipEnvMap.value=Ne.isCubeTexture&&Ne.isRenderTargetTexture===!1?-1:1),te.isMeshStandardMaterial&&te.envMap===null&&Q.environment!==null&&(I.envMapIntensity.value=Q.environmentIntensity),en&&(Ut.setValue(X,"toneMappingExposure",M.toneMappingExposure),et.needsLights&&Xl(I,Dr),we&&te.fog===!0&&ye.refreshFogUniforms(I,we),ye.refreshMaterialUniforms(I,te,G,$,v.state.transmissionRenderTarget[k.id]),Js.upload(X,Pr(et),I,ht)),te.isShaderMaterial&&te.uniformsNeedUpdate===!0&&(Js.upload(X,Pr(et),I,ht),te.uniformsNeedUpdate=!1),te.isSpriteMaterial&&Ut.setValue(X,"center",ee.center),Ut.setValue(X,"modelViewMatrix",ee.modelViewMatrix),Ut.setValue(X,"normalMatrix",ee.normalMatrix),Ut.setValue(X,"modelMatrix",ee.matrixWorld),te.isShaderMaterial||te.isRawShaderMaterial){let tn=te.uniformsGroups;for(let Wt=0,_i=tn.length;Wt<_i;Wt++){let Hi=tn[Wt];ct.update(Hi,ln),ct.bind(Hi,ln)}}return ln}function Xl(k,Q){k.ambientLightColor.needsUpdate=Q,k.lightProbe.needsUpdate=Q,k.directionalLights.needsUpdate=Q,k.directionalLightShadows.needsUpdate=Q,k.pointLights.needsUpdate=Q,k.pointLightShadows.needsUpdate=Q,k.spotLights.needsUpdate=Q,k.spotLightShadows.needsUpdate=Q,k.rectAreaLights.needsUpdate=Q,k.hemisphereLights.needsUpdate=Q}function ql(k){return k.isMeshLambertMaterial||k.isMeshToonMaterial||k.isMeshPhongMaterial||k.isMeshStandardMaterial||k.isShadowMaterial||k.isShaderMaterial&&k.lights===!0}this.getActiveCubeFace=function(){return C},this.getActiveMipmapLevel=function(){return O},this.getRenderTarget=function(){return F},this.setRenderTargetTextures=function(k,Q,ae){let te=ke.get(k);te.__autoAllocateDepthBuffer=k.resolveDepthBuffer===!1,te.__autoAllocateDepthBuffer===!1&&(te.__useRenderToTexture=!1),ke.get(k.texture).__webglTexture=Q,ke.get(k.depthTexture).__webglTexture=te.__autoAllocateDepthBuffer?void 0:ae,te.__hasExternalTextures=!0},this.setRenderTargetFramebuffer=function(k,Q){let ae=ke.get(k);ae.__webglFramebuffer=Q,ae.__useDefaultFramebuffer=Q===void 0};let $l=X.createFramebuffer();this.setRenderTarget=function(k,Q=0,ae=0){F=k,C=Q,O=ae;let te=!0,ee=null,we=!1,Ie=!1;if(k){let Ne=ke.get(k);if(Ne.__useDefaultFramebuffer!==void 0)Be.bindFramebuffer(X.FRAMEBUFFER,null),te=!1;else if(Ne.__webglFramebuffer===void 0)ht.setupRenderTarget(k);else if(Ne.__hasExternalTextures)ht.rebindTextures(k,ke.get(k.texture).__webglTexture,ke.get(k.depthTexture).__webglTexture);else if(k.depthBuffer){let Ke=k.depthTexture;if(Ne.__boundDepthTexture!==Ke){if(Ke!==null&&ke.has(Ke)&&(k.width!==Ke.image.width||k.height!==Ke.image.height))throw new Error("WebGLRenderTarget: Attached DepthTexture is initialized to the incorrect size.");ht.setupDepthRenderbuffer(k)}}let tt=k.texture;(tt.isData3DTexture||tt.isDataArrayTexture||tt.isCompressedArrayTexture)&&(Ie=!0);let nt=ke.get(k).__webglFramebuffer;k.isWebGLCubeRenderTarget?(Array.isArray(nt[Q])?ee=nt[Q][ae]:ee=nt[Q],we=!0):k.samples>0&&ht.useMultisampledRTT(k)===!1?ee=ke.get(k).__webglMultisampledFramebuffer:Array.isArray(nt)?ee=nt[ae]:ee=nt,B.copy(k.viewport),U.copy(k.scissor),H=k.scissorTest}else B.copy(ge).multiplyScalar(G).floor(),U.copy(De).multiplyScalar(G).floor(),H=$e;if(ae!==0&&(ee=$l),Be.bindFramebuffer(X.FRAMEBUFFER,ee)&&te&&Be.drawBuffers(k,ee),Be.viewport(B),Be.scissor(U),Be.setScissorTest(H),we){let Ne=ke.get(k.texture);X.framebufferTexture2D(X.FRAMEBUFFER,X.COLOR_ATTACHMENT0,X.TEXTURE_CUBE_MAP_POSITIVE_X+Q,Ne.__webglTexture,ae)}else if(Ie){let Ne=Q;for(let tt=0;tt<k.textures.length;tt++){let nt=ke.get(k.textures[tt]);X.framebufferTextureLayer(X.FRAMEBUFFER,X.COLOR_ATTACHMENT0+tt,nt.__webglTexture,ae,Ne)}}else if(k!==null&&ae!==0){let Ne=ke.get(k.texture);X.framebufferTexture2D(X.FRAMEBUFFER,X.COLOR_ATTACHMENT0,X.TEXTURE_2D,Ne.__webglTexture,ae)}P=-1},this.readRenderTargetPixels=function(k,Q,ae,te,ee,we,Ie,Ge=0){if(!(k&&k.isWebGLRenderTarget)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");return}let Ne=ke.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Ie!==void 0&&(Ne=Ne[Ie]),Ne){Be.bindFramebuffer(X.FRAMEBUFFER,Ne);try{let tt=k.textures[Ge],nt=tt.format,Ke=tt.type;if(!je.textureFormatReadable(nt)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in RGBA or implementation defined format.");return}if(!je.textureTypeReadable(Ke)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in UnsignedByteType or implementation defined type.");return}Q>=0&&Q<=k.width-te&&ae>=0&&ae<=k.height-ee&&(k.textures.length>1&&X.readBuffer(X.COLOR_ATTACHMENT0+Ge),X.readPixels(Q,ae,te,ee,Ze.convert(nt),Ze.convert(Ke),we))}finally{let tt=F!==null?ke.get(F).__webglFramebuffer:null;Be.bindFramebuffer(X.FRAMEBUFFER,tt)}}},this.readRenderTargetPixelsAsync=async function(k,Q,ae,te,ee,we,Ie,Ge=0){if(!(k&&k.isWebGLRenderTarget))throw new Error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");let Ne=ke.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Ie!==void 0&&(Ne=Ne[Ie]),Ne)if(Q>=0&&Q<=k.width-te&&ae>=0&&ae<=k.height-ee){Be.bindFramebuffer(X.FRAMEBUFFER,Ne);let tt=k.textures[Ge],nt=tt.format,Ke=tt.type;if(!je.textureFormatReadable(nt))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in RGBA or implementation defined format.");if(!je.textureTypeReadable(Ke))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in UnsignedByteType or implementation defined type.");let ot=X.createBuffer();X.bindBuffer(X.PIXEL_PACK_BUFFER,ot),X.bufferData(X.PIXEL_PACK_BUFFER,we.byteLength,X.STREAM_READ),k.textures.length>1&&X.readBuffer(X.COLOR_ATTACHMENT0+Ge),X.readPixels(Q,ae,te,ee,Ze.convert(nt),Ze.convert(Ke),0);let Et=F!==null?ke.get(F).__webglFramebuffer:null;Be.bindFramebuffer(X.FRAMEBUFFER,Et);let Xe=X.fenceSync(X.SYNC_GPU_COMMANDS_COMPLETE,0);return X.flush(),await sm(X,Xe,4),X.bindBuffer(X.PIXEL_PACK_BUFFER,ot),X.getBufferSubData(X.PIXEL_PACK_BUFFER,0,we),X.deleteBuffer(ot),X.deleteSync(Xe),we}else throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: requested read bounds are out of range.")},this.copyFramebufferToTexture=function(k,Q=null,ae=0){let te=Math.pow(2,-ae),ee=Math.floor(k.image.width*te),we=Math.floor(k.image.height*te),Ie=Q!==null?Q.x:0,Ge=Q!==null?Q.y:0;ht.setTexture2D(k,0),X.copyTexSubImage2D(X.TEXTURE_2D,ae,0,0,Ie,Ge,ee,we),Be.unbindTexture()};let pa=X.createFramebuffer(),Yl=X.createFramebuffer();this.copyTextureToTexture=function(k,Q,ae=null,te=null,ee=0,we=null){we===null&&(ee!==0?(ks("WebGLRenderer: copyTextureToTexture function signature has changed to support src and dst mipmap levels."),we=ee,ee=0):we=0);let Ie,Ge,Ne,tt,nt,Ke,ot,Et,Xe,Ft=k.isCompressedTexture?k.mipmaps[we]:k.image;if(ae!==null)Ie=ae.max.x-ae.min.x,Ge=ae.max.y-ae.min.y,Ne=ae.isBox3?ae.max.z-ae.min.z:1,tt=ae.min.x,nt=ae.min.y,Ke=ae.isBox3?ae.min.z:0;else{let vt=Math.pow(2,-ee);Ie=Math.floor(Ft.width*vt),Ge=Math.floor(Ft.height*vt),k.isDataArrayTexture?Ne=Ft.depth:k.isData3DTexture?Ne=Math.floor(Ft.depth*vt):Ne=1,tt=0,nt=0,Ke=0}te!==null?(ot=te.x,Et=te.y,Xe=te.z):(ot=0,Et=0,Xe=0);let At=Ze.convert(Q.format),et=Ze.convert(Q.type),Lt;Q.isData3DTexture?(ht.setTexture3D(Q,0),Lt=X.TEXTURE_3D):Q.isDataArrayTexture||Q.isCompressedArrayTexture?(ht.setTexture2DArray(Q,0),Lt=X.TEXTURE_2D_ARRAY):(ht.setTexture2D(Q,0),Lt=X.TEXTURE_2D),X.pixelStorei(X.UNPACK_FLIP_Y_WEBGL,Q.flipY),X.pixelStorei(X.UNPACK_PREMULTIPLY_ALPHA_WEBGL,Q.premultiplyAlpha),X.pixelStorei(X.UNPACK_ALIGNMENT,Q.unpackAlignment);let bt=X.getParameter(X.UNPACK_ROW_LENGTH),ln=X.getParameter(X.UNPACK_IMAGE_HEIGHT),hr=X.getParameter(X.UNPACK_SKIP_PIXELS),en=X.getParameter(X.UNPACK_SKIP_ROWS),Dr=X.getParameter(X.UNPACK_SKIP_IMAGES);X.pixelStorei(X.UNPACK_ROW_LENGTH,Ft.width),X.pixelStorei(X.UNPACK_IMAGE_HEIGHT,Ft.height),X.pixelStorei(X.UNPACK_SKIP_PIXELS,tt),X.pixelStorei(X.UNPACK_SKIP_ROWS,nt),X.pixelStorei(X.UNPACK_SKIP_IMAGES,Ke);let Ut=k.isDataArrayTexture||k.isData3DTexture,I=Q.isDataArrayTexture||Q.isData3DTexture;if(k.isDepthTexture){let vt=ke.get(k),tn=ke.get(Q),Wt=ke.get(vt.__renderTarget),_i=ke.get(tn.__renderTarget);Be.bindFramebuffer(X.READ_FRAMEBUFFER,Wt.__webglFramebuffer),Be.bindFramebuffer(X.DRAW_FRAMEBUFFER,_i.__webglFramebuffer);for(let Hi=0;Hi<Ne;Hi++)Ut&&(X.framebufferTextureLayer(X.READ_FRAMEBUFFER,X.COLOR_ATTACHMENT0,ke.get(k).__webglTexture,ee,Ke+Hi),X.framebufferTextureLayer(X.DRAW_FRAMEBUFFER,X.COLOR_ATTACHMENT0,ke.get(Q).__webglTexture,we,Xe+Hi)),X.blitFramebuffer(tt,nt,Ie,Ge,ot,Et,Ie,Ge,X.DEPTH_BUFFER_BIT,X.NEAREST);Be.bindFramebuffer(X.READ_FRAMEBUFFER,null),Be.bindFramebuffer(X.DRAW_FRAMEBUFFER,null)}else if(ee!==0||k.isRenderTargetTexture||ke.has(k)){let vt=ke.get(k),tn=ke.get(Q);Be.bindFramebuffer(X.READ_FRAMEBUFFER,pa),Be.bindFramebuffer(X.DRAW_FRAMEBUFFER,Yl);for(let Wt=0;Wt<Ne;Wt++)Ut?X.framebufferTextureLayer(X.READ_FRAMEBUFFER,X.COLOR_ATTACHMENT0,vt.__webglTexture,ee,Ke+Wt):X.framebufferTexture2D(X.READ_FRAMEBUFFER,X.COLOR_ATTACHMENT0,X.TEXTURE_2D,vt.__webglTexture,ee),I?X.framebufferTextureLayer(X.DRAW_FRAMEBUFFER,X.COLOR_ATTACHMENT0,tn.__webglTexture,we,Xe+Wt):X.framebufferTexture2D(X.DRAW_FRAMEBUFFER,X.COLOR_ATTACHMENT0,X.TEXTURE_2D,tn.__webglTexture,we),ee!==0?X.blitFramebuffer(tt,nt,Ie,Ge,ot,Et,Ie,Ge,X.COLOR_BUFFER_BIT,X.NEAREST):I?X.copyTexSubImage3D(Lt,we,ot,Et,Xe+Wt,tt,nt,Ie,Ge):X.copyTexSubImage2D(Lt,we,ot,Et,tt,nt,Ie,Ge);Be.bindFramebuffer(X.READ_FRAMEBUFFER,null),Be.bindFramebuffer(X.DRAW_FRAMEBUFFER,null)}else I?k.isDataTexture||k.isData3DTexture?X.texSubImage3D(Lt,we,ot,Et,Xe,Ie,Ge,Ne,At,et,Ft.data):Q.isCompressedArrayTexture?X.compressedTexSubImage3D(Lt,we,ot,Et,Xe,Ie,Ge,Ne,At,Ft.data):X.texSubImage3D(Lt,we,ot,Et,Xe,Ie,Ge,Ne,At,et,Ft):k.isDataTexture?X.texSubImage2D(X.TEXTURE_2D,we,ot,Et,Ie,Ge,At,et,Ft.data):k.isCompressedTexture?X.compressedTexSubImage2D(X.TEXTURE_2D,we,ot,Et,Ft.width,Ft.height,At,Ft.data):X.texSubImage2D(X.TEXTURE_2D,we,ot,Et,Ie,Ge,At,et,Ft);X.pixelStorei(X.UNPACK_ROW_LENGTH,bt),X.pixelStorei(X.UNPACK_IMAGE_HEIGHT,ln),X.pixelStorei(X.UNPACK_SKIP_PIXELS,hr),X.pixelStorei(X.UNPACK_SKIP_ROWS,en),X.pixelStorei(X.UNPACK_SKIP_IMAGES,Dr),we===0&&Q.generateMipmaps&&X.generateMipmap(Lt),Be.unbindTexture()},this.initRenderTarget=function(k){ke.get(k).__webglFramebuffer===void 0&&ht.setupRenderTarget(k)},this.initTexture=function(k){k.isCubeTexture?ht.setTextureCube(k,0):k.isData3DTexture?ht.setTexture3D(k,0):k.isDataArrayTexture||k.isCompressedArrayTexture?ht.setTexture2DArray(k,0):ht.setTexture2D(k,0),Be.unbindTexture()},this.resetState=function(){C=0,O=0,F=null,Be.reset(),Fe.reset()},typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}get coordinateSystem(){return ci}get outputColorSpace(){return this._outputColorSpace}set outputColorSpace(e){this._outputColorSpace=e;let t=this.getContext();t.drawingBufferColorSpace=wt._getDrawingBufferColorSpace(e),t.unpackColorSpace=wt._getUnpackColorSpace()}};var{sin:Ar,cos:Cr,min:dw,max:pw,abs:km,sign:mw}=Math,gw=(i,e,t,n,r,s,c)=>({kind:"solid",x:i,y:e,z:t,rx:n,ry:r,h:s,part:c});function ha(i,e,t){if(i==="village")for(let n=-8;n<14;n++)for(let r of[-1,1])t(n*6.73,r*(26+Ar(n*7)*1.5),0,6.3+Cr(n*3.7),n%3===0?1:0),n%3!==0&&t(n*6.9,r*32.8,0,8.4,3);if(i==="track")for(let n=-10;n<26;n++)t(n*4.1,46.5+.4*Ar(4*n),0,3.3+.9*Cr(17*n),n%2?0:3);if(["pavers","steps","slalom"].includes(i))for(let n=-8;n<16;n++)for(let r of[-1,1]){let s=n*5.55,c=r*(18+2*Ar(n));t(s,c,e(s,c),5+1.6*Cr(n),n%2?1:3)}}function tf(i,e,t){if(i==="ridge")for(let n of[-1,1])for(let r=-18;r<=27;r++){let s=r*3.1+1.08*Cr(r*6.53),c=n*(18+4*Ar(r*134+n));t(s,c,e(s,c),7+2.6*Ar(7*r+n))}}function nf(i,e,t){if(i==="valley")for(let n of[-1,1])for(let r=-6;r<=11;r++){let s=r*8.8+1.1+Ar(98*r),c=n*(18+2*Cr(73*r+n));t(s,c,e(s,c)-1,5.9+.9*Ar(r),4.5,10.5+3.5*Cr(67*r+n)),r%2===0&&t(s,c+n*5,2,4,4,14.5+3.5*Cr(15*r+n))}}function rf(i,e,t){if(!(i!=="valley"&&i!=="ridge"))for(let n of[-1,1])for(let r=-7;r<=13;r++){let s=r*6.36+1.13*Ar(17*r+n),c=n*(7.6+.91*Cr(31*r+n));t(s,c,e(s,c),1.44,.91,.32)}}function sf(i,e){if(i.key==="ridge")for(let t of[-1,1])for(let n=-2;n<=6;n++){let r=n*12,s=t*5.55,c=i.height(r,s);i.obstacles.some(l=>km(l.x-r)<l.rx&&km(l.y-s)<l.ry)||e(r,s,c)}}var of=33;function Bm(i){let{key:e,height:t,obstacles:n}=i,r=[],s=(...u)=>r.push(gw(...u));function c(u,h,p,f){let m=f/5.4;s(u+.23*m,h,p+1.65*m,2.32*m,2.42*m,4.68*m,"canopy")}function l(u,h,p,f){let m=f/5.4;s(u+.23*m,h,p,2.32*m,2.42*m,6.33*m,"grove")}for(let u of n){let{x:h,y:p,z:f,kind:m,h:g}=u,x=mw(p);switch(m){case"tree":c(h,p,f,g);break;case"pine":s(h,p,f+g*.145,g*.246,g*.246,g*.87,"needles");break;case"lamp":e==="crossing"?s(h,p,g-.54,.67,.2,.54,"lamp head"):s(h,p-x*1.05,g-.08,.18,1.11,.66,"lamp arm");break;case"house":s(h,p-x*4.99,f,1.06,.53,3.06,"porch");break;case"rail":{let b=f,y=f;for(let v=-7;v<=7;v++){let T=t(h+v*1.065,p);b=dw(b,T),y=pw(y,T)}u.z=b-.04,u.h=y+.95-u.z;break}case"crag":{u.z=f-2,u.h=g+2;break}}}if(ha(e,t,l),tf(e,t,(u,h,p,f)=>s(u,h,p,f*.246,f*.246,f*1.015,"forest pine")),nf(e,t,(u,h,p,f,m,g)=>s(u,h,p-2,f,m,g+2,"outcrop")),rf(e,t,(u,h,p,f,m,g)=>s(u,h,p-.32,f,m,g+.32,"scree")),sf(i,(u,h,p)=>s(u,h,p,.066,.066,.86,"post")),e==="track"){let u=of;s(28.5,21.75+u,0,76,4.9,5.01,"grandstand"),s(28.5,21.18+u,4.9,76,5.5,3.62,"stadium roof");for(let h=-10;h<26;h++)h%3||s(h*4.1+.18,10.5+u,0,.39,.72,.99,"hurdle");for(let h=-1;h<=2;h++){let p=h*40+15;s(p,28+u,0,.145,.145,14.2,"tower"),s(p,28+u,13.93,1.63,.2,1.13,"floodlights")}}return n.concat(r)}var{PI:eo,sin:ar,cos:fa,min:af,max:cf,floor:ua,abs:Ks,exp:_w}=Math,Qs=(...i)=>new K(...i),zm=(...i)=>new Dt(...i);function lf(i=9837){return()=>(i=Math.imul(i,1664525)+1013904223>>>0,i/4294967296)}function Vm(i,e=192){let t=new Uint8Array(e*e*4);for(let r=0;r<t.length;r+=4){let s=229+51*(i()-.5);t[r]=t[r+1]=t[r+2]=s,t[r+3]=255}let n=new Vs(t,e,e,Rn);return n.needsUpdate=!0,n.wrapS=n.wrapT=Ns,n.generateMipmaps=!0,n.anisotropy=4,n.magFilter=Bn,n.minFilter=ki,n}function Hm(i,e){let t=lf(),n=new Je,r=new Kn,s=Qs(),c=Qs(),l=Qs(0,0,1),u=new Map,h=zm(),p=new Mn,f={box:()=>new br,rod:()=>new Zr(.5,.5,1,10).rotateX(eo/2),taper:()=>new Zr(.16,.5,1,7).rotateX(eo/2),ball:()=>new Zo(.5),crown:()=>new Jo(.5,1),cone:()=>new $o(.5,1,8).rotateX(eo/2)};function m(R,C,O,F,P,A,B,U,H,W=!0){let Y=R+(W?"":"0");u.has(Y)||u.set(Y,{shape:f[R](),casts:W,items:[]}),typeof H=="number"?r.setFromAxisAngle(l,H):H?.isQuaternion?r.copy(H):H?r.setFromEuler(p.set(...H)):r.identity(),h.compose(c.set(C,O,F),r,s.set(P,A,B)),u.get(Y).items.push([h.clone(),n.set(U).clone()])}function g(){let R=new di({side:hi});for(let[C,{shape:O,casts:F,items:P}]of u){let A=new Go(O,R,P.length);P.forEach(([B,U],H)=>{A.setMatrixAt(H,B),A.setColorAt(H,U)}),A.name=C,A.receiveShadow=!0,A.castShadow=F,i.add(A)}u.clear()}function x(...R){m("box",...R)}function b(R,C,O,F,P,A,B,U=!0){m("rod",R,C,O,2*F,2*F,P,A,B,U)}function y(R,C,O,F,P=!0){let A=Qs(...C).sub(Qs(...R)),B=A.length(),U=new Kn().setFromUnitVectors(l,A.normalize());b((R[0]+C[0])/2,(R[1]+C[1])/2,(R[2]+C[2])/2,O,B,F,U,P)}function v(R,C,O,F=5.4,P=0){let A=F/5.4,B=[7508806,7504959,10268226,7576930][P%4],U=new Je(B);b(R,C,O+1.55*A,.15*A,3.1*A,6704441);for(let H=0;H<4;H++){let W=H*eo*2/3,Y=(H===3?0:.93)*A,q=(2.5+t()*.7)*A,$=R+fa(W)*Y,G=C+ar(W)*Y,j=O+(H===3?4.6:3.37+t()*.25)*A;H<3&&y([R,C,O+1.85*A],[$,G,j],.089*A,7821119),m("ball",$,G,j,q,q,q*1.07,U.clone().multiplyScalar(H===3?1.32:.84+H*.12),W)}}let T=[];function w(R,C,O,F,P,A,B=[0,0,0],U="#fff",H="#11404a"){T.push({text:R,x:C,y:O,z:F,w:P,h:A,rotation:B,fg:U,bg:H})}function M(){if(!T.length||typeof document>"u")return;let R=new Map;for(let $ of T){let G=[$.text,$.fg,$.bg].join("|");R.has(G)||R.set(G,R.size),$.i=R.get(G)}let C=8,O=192,F=Math.ceil(R.size/C),P=document.createElement("canvas");P.width=C*O,P.height=F*O;let A=P.getContext("2d"),B=[],U=[],H=[];T.forEach(({text:$,x:G,y:j,z:ie,w:ge,h:De,rotation:$e,fg:at,bg:rt,i:le},ce)=>{let be=le%C,We=ua(le/C),Ce=Math.round(O*.07);A.fillStyle=rt,A.fillRect(be*O,We*O,O,O),A.fillStyle=at,A.font="bold 130px Arial,sans-serif",A.textAlign="center",A.textBaseline="middle",A.fillText($,O*(be+.5),O*(We+.55),O-2*Ce);let de=zm().makeRotationFromEuler(new Mn(...$e));for(let[X,st]of[[0,0],[1,0],[1,1],[0,1]]){let He=Qs((X-.5)*ge,(st-.5)*De,0).applyMatrix4(de);B.push(He.x+G,He.y+j,He.z+ie),U.push((be+.006+X*.988)/C,1-(We+.994-st*.988)/F)}let Pe=ce*4;H.push(Pe,Pe+1,Pe+2,Pe,Pe+2,Pe+3)});let W=new zt;W.setAttribute("position",new lt(B,3)),W.setAttribute("uv",new lt(U,2)),W.setIndex(H);let Y=new Wo(P);Y.colorSpace=xn,Y.anisotropy=4;let q=new ui({map:Y,side:wn,transparent:!0,alphaTest:.2});i.add(new kt(W,q))}return{root:i,key:e,rng:t,instance:m,box:x,rod:b,line:y,tree:v,flush:()=>{g(),M()},sign:w}}function Gm(i,e,t,n){let r=t==="valley",s=t==="ridge",c=r?15917512:s?13952236:14412270;i.background=new Je(c),i.fog=new Vo(c,r?.021:s?.012:.017);let l=new Qo(16186367,r?14592892:12826782,1.49);l.position.set(0,0,1);let u=new ta(16773596,2.01),h=globalThis.matchMedia?.("(pointer: coarse)").matches?1024:1536;u.castShadow=!0,u.shadow.mapSize.set(h,h),Object.assign(u.shadow.camera,{left:-14,right:14,top:14,bottom:-14,near:.5,far:48}),u.shadow.camera.updateProjectionMatrix(),u.shadow.bias=-19e-5,u.shadow.normalBias=.012,e.add(u,u.target,l);let p=new li;e.add(p);let f=new jo(142,40,24).rotateX(eo/2),m=[],g=f.attributes.position;for(let b=0;b<g.count;b++){let y=new Je(c).lerp(new Je(r?6526901:6593475),af(1,cf(0,g.getZ(b)/75)));m.push(y.r,y.g,y.b)}f.setAttribute("color",new lt(m,3)),p.add(new kt(f,new ui({side:cn,fog:!1,vertexColors:!0,depthWrite:!1})));let x=lf(97);for(let b=0;b<2;b++){let y=[],v=[],T=[],M=82-19*b,R=new Je(r?11434843:s?5798022:5666907);for(let O=0;O<232;O++){let F=O*2*eo/232,P=M+x()*6,A=(1.6+.45*ar(5*F)+.26*fa(9*F)+.21*ar(18*F)+.18*x())*(s?16:r?9:4)*(1-b*.43);for(let B=0;B<4;B++){let U=B===0?-7:B===1?A*.56:B===2?A*.83:A,H=P*(.72+B*.09);y.push(H*fa(F),H*ar(F),U);let W=(s&&U>23?new Je(15529462):R.clone()).multiplyScalar(.8+.12*B+x()*.15);v.push(W.r,W.g,W.b)}for(let B=0;B<3;B++){let U=O*4+B,H=(O+1)%232*4+B;T.push(U,H,H+1,U,H+1,U+1)}}let C=new zt;C.setAttribute("position",new lt(y,3)),C.setAttribute("color",new lt(v,3)),C.setIndex(T),p.add(new kt(C,new ui({vertexColors:!0,side:wn})))}return{sun:u,horizon:p}}function Wm(i,{key:e,height:t,flat:n}){let r=e==="valley",s=e==="ridge",c=e==="pavers",l=e==="steps",u=lf(7783),h=new Je(r?14266496:s?9807454:l?12567484:c?11449004:8167777),p=new Je(r?9986883:10129783),f=n?300:180,m=n?96:720,g=n?96:l?8:160,x=new Mr(f,f,m,g),b=x.attributes.position,y=[];for(let w=0;w<b.count;w++){let M=b.getX(w),R=g*.5-ua(w/(m+1)),C=n||l?b.getY(w):Math.sign(R)*(Ks(R)<=40?Ks(R)*.25:10+(Ks(R)-40)*2);b.setY(w,C),x.attributes.uv.setY(w,.5+C/f);let O=t(M,C);b.setZ(w,O-(n?.025:0));let F=h.clone(),P=1+.039*ar(.56*M-C)+.04*fa(C*1.1+M*.07)+u()*.035;if(r||s){let A=Ks(C-1.65*ar(M*.14)),B=.23+.18*ar(.71*M-.46*C)+.12*ar(.83*C+.51*M)+u()*.108;s&&(B+=.36*_w(-.039*C*C)),r&&(B+=cf(0,af(.5,(A-4.6)*.06))),F.lerp(p,af(1,cf(0,B))),P+=.08*fa(.12*M+.34*C)-u()*.085}if(l&&(P=(ua(M*.4+.6)%2===0?.99:.89)+u()*.035),c){let A=ua(C/2),B=M-(A&1?1.5:0),U=ua(B/3);P=.91+.11*ar(U*2.495+A*27.64)+u()*.045,(Ks(B-3*U)<.06||Ks(C-2*A)<.16)&&(P*=.72)}F.multiplyScalar(P),y.push(F.r,F.g,F.b)}let v=Vm(u);v.repeat.set(f/5,f/5),x.setAttribute("color",new lt(y,3)),x.computeVertexNormals();let T=new kt(x,new di({vertexColors:!0,map:v}));T.receiveShadow=!0,i.root.add(T)}function cr(i,e,t,n,r,s,c,l=4){let u=Vm(i.rng,256);u.repeat.set(r/l,s/l);let h=new kt(new Mr(r,s),new di({color:c,map:u}));h.position.set(e,t,n),h.receiveShadow=!0,i.root.add(h)}var{PI:to,sin:vw}=Math,Zt=15657436,Bl=2312531,rs=8688020,zi=3686211,kl=4020834,yw=14842416;function Xm(i,e){let{box:t,tree:n,sign:r}=i,s=(c,l,u,h,p=Zt,f=.005)=>t(c,l,f,u,h,.002,p,0,!1);cr(i,0,0,0,272,12,11554615);for(let c of[-1,1]){cr(i,0,c*6.9,-.009,272,1.8,12237229);for(let l=-24;l<=48;l++)s(l*2.4,c*6.9,.022,1.76,8947326,-.006);s(0,c*5.93,272,.11,15460825)}for(let c=0;c<=8;c++)s(0,1.31*(c-4),272,.046);for(let c=0;c<8;c++){let l=(c-3.5)*1.31;r(String(8-c),-.68,l,.012,.75,.88,[0,0,-to/2],"#fff7e2","rgba(0,0,0,0)");for(let u=-3;u<=10;u++)s(u*10+4,l+.63,.09,.21,(u+c)%3===0?14857534:6268851,.009)}for(let c of[-10,0,.24,50,100])s(c,0,.07,10.52);for(let c=-4;c<=12;c++){let l=c*10;s(l,5.63,1.33,.51,Bl,.009),r(l+" m",l,5.63,.013,1.14,.41,[0,0,0])}ha(e.key,e.height,n),xw(i)}function xw(i){let e=of,t=(l,u,...h)=>i.box(l,u+e,...h),n=(l,u,...h)=>i.rod(l,u+e,...h),r=(l,u,h,...p)=>i.sign(l,u,h+e,...p),s=([l,u,h])=>[l,u+e,h],c=(l,u,...h)=>i.line(s(l),s(u),...h);for(let l=-2;l<=5;l++){let u=l*19;t(u,24,1.6,18.9,3.3,3.2,6847613),t(u,17.15,.46,18.95,.42,.96,4875105),t(u,16.92,.74,18.99,.08,.07,14201694);for(let h=0;h<8;h++){let p=17.9+h*.85,f=1.01+h*.49;t(u,p,f-.42,18.9,.91,.88,8557460);for(let m of[-1,1])for(let g=0;g<3;g++){let x=u+m*(1.83+g*2.53),b=[3038308,2578270,3699831,10138285][(g+((l+h)%4===0?2:h))%4];t(x,p,f+.12,2.43,.54,.16,b),t(x,p+.27,f+.32,2.43,.1,.43,b)}}for(let h of[-1,1]){let p=u+h*8.7;n(p,24,4,.13,8,4346457),c([p,23.68,5],[p,18,8.08],.076,rs),c([p,23.68,5],[p,23.68,7.64],.092,rs)}t(u,21.2,7.95,18.84,10.8,.22,11646126,[-.067,0,0]),t(u,15.84,8.27,18.9,.16,.39,3166557),t(u,15.78,8.46,18.98,.15,.072,15454088),r(l%2?"OPILIO":"TRACK",u,16.9,.43,3.1,.47,[to/2,0,0],"#eff5eb","#27494d")}for(let l=-10;l<26;l++){let u=l*4.1;if(l%3===0){let h=10.5;for(let p of[-1,1])t(u+.19,h+p*.67,.04,.72,.055,.066,zi),n(u,h+p*.67,.48,.021,.9,rs);t(u,h,.93,.05,1.43,.11,16053229);for(let p=-1;p<=1;p++)t(u-.002,h+p*.46,.93,.06,.21,.105,Bl)}}for(let l=-1;l<=2;l++){let u=l*40+15;n(u,28,7.1,.14,14.2,rs);for(let h=0;h<2;h++)for(let p=-2;p<=2;p++)t(u+p*.66,28,14.2+h*.57,.6,.32,.54,5923686),t(u+p*.66,27.82,14.2+h*.57,.5,.03,.42,16248531)}}function Sw(i,e){let{x:t,y:n,wall:r,roof:s}=e,c=Math.sign(n),{box:l,rod:u,line:h}=i;l(t,n,1.71,7.4,8.3,3.42,r),l(t,n,.24,7.5,8.4,.52,12102041),l(t,n,3.36,7.56,8.4,.17,Zt);for(let f=0;f<6;f++)l(t,n,3.5+f*.28,7.5-(f+.5)*1.18,8.24,.3,r);for(let f of[-1,1]){l(t+f*1.99,n,4.26,4.51,8.96,.18,s,[0,f*.45,0]),l(t+f*1.99,n-c*4.5,4.25,4.51,.13,.24,Zt,[0,f*.45,0]),l(t+f*3.97,n,3.29,.1,8.96,.13,Zt);for(let m of[-1,1]){let g=t+m*3.71;l(g,n+f*1.98,1.95,.1,1.7,1.53,Zt),l(g+m*.06,n+f*1.98,1.95,.051,1.53,1.33,kl),l(g+m*.09,n+f*1.98,1.95,.05,.067,1.37,Zt)}}let p=n-c*4.15;l(t,n,5.18,.2,9,.14,s),l(t-2.36,n+2,4.63,.78,.72,2.11,10776408),l(t-2.36,n+2,5.73,.88,.82,.14,zi);for(let f of[-1,1]){let m=t+f*2.1;l(m,p,1.87,1.89,.15,1.66,Zt),l(m,p-c*.098,1.89,1.69,.08,1.41,kl),l(m,p-c*.146,1.88,.058,.06,1.45,Zt),l(m,p-c*.151,1.88,1.72,.055,.058,Zt),l(m,p-c*.157,1.04,2,.31,.105,Zt)}l(t,p,1.33,1.26,.25,2.58,Zt),l(t,p-c*.136,1.3,1.09,.08,2.45,4677205),l(t,p-c*.186,1.93,.72,.05,.75,kl),l(t+.38,p-c*.2,1.16,.05,.065,.12,15186778),l(t,p-c*.52,.127,2,.99,.25,11906720),l(t,p-c*.57,2.87,2.12,1.55,.11,s,[c*.15,0,0]);for(let f of[-1,1])u(t+f*.91,p-c*.98,1.47,.052,2.8,Zt);l(t,p-c*1.8,.002,1.39,2.99,.002,14538953,0,!1)}function bw(i,e){let{x:t,y:n,rx:r,ry:s,h:c,paint:l}=e,{box:u,rod:h}=i,p=Math.sign(n);u(t,n,.57,4.23,1.76,.59,l),u(t-p*.12,n,.86,3.95,1.7,.18,l),u(t,n,1.116,2*r-.34,2*s-.18,.56,kl),u(t,n,c-.055,2*r,2*s,.11,l);for(let f of[-1,1]){let m=n+f*.785;for(let g of[-1,1]){let x=t+g*1.39;h(x,m,.34,.337,.156,2370093,[to/2,0,0]),h(x,m+f*.082,.34,.18,.03,rs,[to/2,0,0]),u(t+g*2.1,n+f*.58,.62,.11,.42,.22,g===p?16314305:12265243),u(t+g*(r-.17),m-f*.095,1.12,.1,.066,.59,l)}u(t-p*.21,m-f*.084,1.12,.105,.06,.56,zi),u(t-p*1.28,m-f*.084,1.12,.076,.06,.56,l),u(t,m-f*.108,c-.021,2*r-.37,.047,.04,zi),u(t+p*.8,m+f*.032,.97,.26,.14,.145,l),u(t+f*2.11,n,.39,.114,1.6,.132,zi)}u(t+p*2.125,n,.61,.065,.73,.16,zi),u(t+p*2.15,n,.52,.03,.4,.112,Zt)}function Mw(i,e){let{x:t,y:n,shirt:r}=e,{instance:s,rod:c,line:l}=i,u=vw(t)>0?12155987:14921089;s("ball",t,n,1.665,.28,.27,.335,u),s("ball",t,n,1.773,.294,.276,.162,4797994),c(t,n,1.47,.073,.21,u),s("ball",t,n,1.176,.364,.51,.715,r);for(let h of[-1,1]){let p=[t,n+h*.1,.96],f=[t+.1*h+.08,n+h*.12,.535],m=[t+.22*h,n+h*.12,.119];l(p,f,.101,Bl),l(f,m,.07,Bl),s("ball",m[0]+.056,m[1],.099,.341,.16,.134,zi);let g=[t,n+h*.18,1.37],x=[t-.14*h,n+h*.255,1.08],b=[t-.28*h+.1,n+h*.26,.867];l(g,x,.077,r),l(x,b,.052,u),s("ball",...b,.11,.11,.152,u)}}function qm(i,e){let{box:t,rod:n,line:r,sign:s,tree:c}=i,l=6844275,u=13814719;cr(i,0,0,0,232,12.7,l);for(let p of[-60,-20,20,60])cr(i,p,0,.002,10.5,151,l);let h=(p,f,m,g,x=Zt,b=.009)=>t(p,f,b,m,g,.002,x,0,!1);for(let p=-2;p<=2;p++){let f=p*40;for(let m of[-1,1]){h(f,.103*m,28,.094,15971656),h(f,4*m,28,.084),t(f,m*7.5,.003,29.25,2.14,.004,u,0,!1),t(f,m*6.39,.006,29.34,.218,.005,Zt,0,!1);for(let x=-7;x<=7;x++)h(f+x*2,m*7.5,.019,2.18,11643293,.008);let g=f+m*13.53;h(g-m*.84,-3*m,.27,5.92);for(let x=0;x<10;x++)h(g,-5.42+x*1.2,1.27,.49);h(f+20+.103*m,m*24,.094,32,15971656);for(let x=0;x<9;x++)h(f+20-4.66+x*1.16,m*7.28,.53,1.29)}}for(let p of e.obstacles){let{kind:f,x:m,y:g,h:x}=p;switch(f){case"house":Sw(i,p);break;case"car":bw(i,p);break;case"tree":c(m,g,0,x,p.season);break;case"person":Mw(i,p);break;case"lamp":n(m,g,x*.5,.089,x,zi),r([m,g,x],[m,g-Math.sign(g)*1.78,x+.52],.058,zi),t(m,g-Math.sign(g)*1.78,x+.49,.36,.75,.113,rs),t(m,g-Math.sign(g)*1.78,x+.42,.33,.72,.03,Zt);break;case"drum":$m(i,m,g,0,x,1);break}}ha(e.key,e.height,c)}function $m(i,e,t,n,r,s){let{rod:c}=i;c(e,t,n+r/2,s*.95,r,yw);for(let l of[.27,.59,.85])c(e,t,n+r*l,s*.98,r*.098,Zt);for(let l of[.043,.965])c(e,t,n+r*l,s,r*.07,zi)}function Ym(i,e){let{box:t,rod:n,tree:r,sign:s,line:c}=i,l=6911865;if(e.key==="slalom"){cr(i,0,0,0,206,18.6,l);for(let u=-20;u<45;u++)t(u*2.5,0,.005,1.3,.055,.002,Zt,0,!1);for(let u of[-1,1])t(0,u*8.39,.005,200,.085,.002,Zt,0,!1)}for(let u of e.obstacles){let{x:h,y:p,z:f,h:m,kind:g}=u;if(g==="pylon")$m(i,h,p,0,m,.62),s(String(u.id),h,p-.622,1.157,.54,.44,[to/2,0,0]);else if(g==="rail"){for(let x=-3;x<=3;x++){let b=h+x*2.13,y=e.height(b,p);n(b,p,y+.4,.082,.83,5135198);for(let v of[.22,.75]){let T=b-1.065,w=b+1.065;c([T,p,e.height(T,p)+v],[w,p,e.height(w,p)+v],.045,rs)}}s(h+" m",h,p-.09,f+.65,1.25,.55,[to/2,0,0])}}if(e.key==="steps")for(let u=0;u<8;u++)for(let h of[6,30,54,78]){let p=u*2.5+h+(h===6||h===54?.62:-.1);t(p,0,e.height(p,0)+.005,.106,17.82,.004,13867331,0,!1)}ha(e.key,e.height,r)}function zl(i,e,t=!1){let{rx:n,ry:r,z:s,x:c,y:l,h:u}=e,{rng:h,root:p}=i,f=new Je(t?13140821:8752007),m=[],g=[];function x(w,M,R,C){m.push(...w,...M,...R);for(let O=0;O<3;O++)g.push(f.r*C,f.g*C,f.b*C)}let b=[[-1,-1],[-.59,-1],[.17,-1],[.91,-1],[1,-1],[1,-.81],[1,.17],[1,.86],[1,1],[.72,1],[-.21,1],[-.83,1],[-1,1],[-1,.68],[-1,-.12],[-1,-.76]],y;for(let[w,M,R]of[[-.5,.04,.52],[.37,.01,.84],[.43,.052,.63],[.48,.017,.62],[.79,.008,.92],[.83,.032,.65],[.89,.009,.78],[1,0,1.02]]){let C=b.map(([O,F])=>{let P=w===1?1:1-M*(.48+h()*1.08);return[n*O*P,r*F*P,u*(w+(w===1?0:.03*(h()-.5)))]});if(y)for(let O=0;O<C.length;O++){let F=(O+1)%C.length,P=R*(.89+h()*.17);x(y[O],y[F],C[F],P),x(y[O],C[F],C[O],P*1.05)}y=C}for(let w=0;w<b.length;w++)x(y[w],y[(w+1)%b.length],[n*.26,-r*.38,u],1.09+h()*.085);let v=new zt;v.setAttribute("position",new lt(m,3)),v.setAttribute("color",new lt(g,3)),v.computeVertexNormals();let T=new kt(v,new di({vertexColors:!0}));T.position.set(c,l,s),T.name="Stone ledge",T.castShadow=T.receiveShadow=!0,p.add(T)}var{sin:hf,cos:uf,PI:Hl,abs:ff,min:df,max:jm,pow:pf,floor:Vl,sign:Km}=Math,Zm=(i,e=.69)=>Km(i)*pf(ff(i),e);function ww(i,e){let{rng:t,root:n}=i,r=[],s=[],c=new Je;function l(p,f,m,g,x=1){r.push(...p,...f,...m),c.copy(g).multiplyScalar(x);for(let b=0;b<3;b++)s.push(c.r,c.g,c.b)}function u(p,f,m,g,x,b,y=!1,v={x:p,y:f,z:m,rx:g,ry:x,h:b}){let T=($,G)=>ff($)<.8*G?$:Km($)*G*(.8+.2*Math.tanh(5*(ff($)/G-.8))),w=($,G,j)=>[v.x+T($-v.x,v.rx),v.y+T(G-v.y,v.ry),jm(v.z-2,df(v.z+v.h,j))],M=y?8:11,R=t()*.66-.33,C=uf(R),O=hf(R),F=.25+t()*.26,P=(t()-.5)*.135,A=.51+t()*.21,B=new Je(e?[12943701,13014899,12881769,11428160][Vl(t()*4)]:[8751490,7700349,9997440][Vl(t()*3)]),U=[];for(let $=0;$<M;$++){let G=($+.29*(t()-.5))*2*Hl/M;U.push([Zm(uf(G),A)*g*(1+t()*.15),Zm(hf(G),A)*x*(1+t()*.15),t()-.5])}let H=e?df(y?5:9,2+Vl(b*1.31)):1;function W($,G,j){return U.map(([ie,ge,De])=>{let $e=ie*G+j*g,at=ge*G,rt=$e*C-at*O,le=$e*O+at*C;return w(p+rt,f+le,m+b*($+.06*De)+P*rt+.052*le)})}let Y=W(-.42,1.12,0),q=[];for(let $=0;$<H;$++){let G=($+1)/H,j=1-G*G*G*F+(t()-.5)*.078,ie=(t()-.5)*.059;q.push([W(G-.09/H,j,ie),.84+t()*.24]),e?q.push([W(G-.033/H,j*.966,ie),1.06],[W(G,j*.944,ie),.66]):q.push([W(G,j*.77,ie),1.06])}for(let[$,G]of q){for(let j=0;j<M;j++){let ie=(j+1)%M,ge=G*(.94+t()*.103);l(Y[j],Y[ie],$[ie],B,ge),l(Y[j],$[ie],$[j],B,ge*1.012)}Y=$}for(let $=0;$<M;$++)l(Y[$],Y[($+1)%M],w(p,f,m+b),B,1.12)}function h(){let p=new zt;p.setAttribute("position",new lt(r,3)),p.setAttribute("color",new lt(s,3)),p.computeVertexNormals();let f=new kt(p,new di({vertexColors:!0}));f.castShadow=!0,f.receiveShadow=!0,f.name="Jointed outcrops",n.add(f)}return{rock:u,bake:h}}function Jm(i,e,t,n,r){let{instance:s,rod:c,rng:l}=i;c(e,t,n+r*.38,.031*r,r*.76,7362115);let u=new Je([3561539,3628620,4418390,5008719][Vl(l()*4)]);for(let h=0;h<4;h++){let p=r*(.49-h*.081);s("cone",e,t,n+r*(.389+h*.149),p,p,r*(.48-.043*h),u.clone().multiplyScalar(.9+h*.105),l()*Hl)}}function Ew(i,e,t){let{rng:n,root:r}=i,s=[],c=[];for(let h of[-1,1])for(let p=0;p<(t?280:550);p++){let f=(n()-.36)*138,m=h*(3.8+pf(n(),1.73)*11.5),g=new Je(t?[8557141,11442768,9338177][p%3]:[7637570,9411648,6649665][p%3]),x=e.height(f,m)-.035,b=(t?.13:.07)+n()*(t?.55:.25);for(let y=0;y<12;y++){let v=n()*Hl*2,T=uf(v)*b,w=hf(v)*b,M=n()*.65,R=.5+n()*.45;s.push(f+M*T-w*.105,m+M*w+T*.105,x,f+M*T+w*.105,m+M*w-T*.105,x,f+T*(M+.29),m+w*(M+.29),x+R*b);for(let C of[.63,.59,1.68])c.push(g.r*C,g.g*C,g.b*C)}}let l=new zt;l.setAttribute("position",new lt(s,3)),l.setAttribute("color",new lt(c,3));let u=new kt(l,new ui({side:wn,vertexColors:!0}));u.name="Grass tufts",r.add(u)}function Qm(i,e){let{rng:t,instance:n,box:r,rod:s}=i,{obstacles:c,height:l}=e,u=e.key==="valley",{rock:h,bake:p}=ww(i,u);for(let f of c){let{kind:m,x:g,y:x,z:b,h:y,rx:v,ry:T}=f;if(m==="pine"&&Jm(i,g,x,b,y),m==="stone"&&zl(i,f,u),m==="crag"){h(g,x,b,v,T,y,!1,f);for(let w=0;w<3;w++){let M=g+(t()-.5)*v*1.6,R=x+(t()-.5)*T*1.7;h(M,R,l(M,R),v*(.14+.27*t()),T*.38,y*(.26+t()*.43),!0,f)}}}nf(e.key,l,(...f)=>h(...f,!0)),tf(e.key,l,(...f)=>Jm(i,...f)),rf(e.key,l,(f,m,g,x,b,y)=>{for(let v=0;v<18;v++){let T=.11+.42*pf(t(),4),w=t()*Hl*2,M=f+(t()*2-1)*(x-T),R=m+(t()*2-1)*(b-T),C=jm(g-y+T*.5,df(g+y-T*.5,l(M,R))),O=u?[10249543,13406294,14199928,11370071][v%4]:[9080704,8749687,11251876][v%3];n("ball",M,R,C,T*1.8,T*1.3,T,O,w,!1)}}),sf(e,(f,m,g)=>{s(f,m,g+.375,.044,.75,8934968),s(f,m,g+.69,.05,.096,15847271),r(f,m,g+.803,.092,.092,.096,7356965)}),Ew(i,e,u),p()}var{PI:lr,sign:Tw}=Math,Aw=13814201,gi=16446689,vn=2308932,mf=5273474,gf=11620407,Gl=16102205,Cw=i=>[lr/2,i===1?0:lr,0],Pn=(i,e,t,n,r,s,c)=>i.box(e,t,n+.004,r,s,.003,c,0,!1);function eg(i){for(let[e,t,n]of[[7.2,1.2,.48],[8,-2.9,.42],[10.4,-1.2,.62],[11,2.9,.55]])i("stone",e,t,1.08,.86,n);i("car",16,1.2,1.95,1,1.3,{paint:15248182});for(let[e,t]of[[26,.75],[32,1.5],[41,2.25],[50,1.5],[56,.75]])i(t===2.25?"roof":"step",e,0,t===2.25?6:3,5.6,t);for(let e of[-1,1]){for(let t=-2;t<=4;t++){let n=18*t+(e===1?3:-2);i("hall",n,e*20.5,7.4,4,6.15+(t+2)%3*.9,{bay:t+3}),i("tree",n+8.8,e*15,.21,.21,5.4,{variant:(t+2)%4})}for(let t=-2;t<=3;t++)i("lamp",t*18+2,e*14,.22,.22,7.4)}}function Rw(i,e){let{x:t,y:n,rx:r,ry:s,h:c,paint:l}=e,{box:u,rod:h}=i;u(t,n,.46,r*2-.08,s*2-.18,.43,l),u(t,n,.67,r*2-.05,s*2-.1,.1,vn),u(t,n,.942,r*2-.24,s*2-.24,.48,2967637),u(t,n,c-.064,r*2,s*2,.128,l);for(let p of[-1,1]){let f=n+p*(s-.097);u(t,f,.944,.105,.067,.48,vn),u(t-.78,f,.944,.075,.067,.48,vn),u(t+.65,f,.944,.12,.067,.48,l);for(let m of[-1,1]){let g=t+m*1.24;h(g,n+p*(s-.11),.307,.307,.213,2435887,[lr/2,0,0]),h(g,n+p*(s-.033),.307,.182,.022,11254201,[lr/2,0,0]),h(g,n+p*(s-.013),.307,.071,.023,vn,[lr/2,0,0]),u(t+m*(r-.095),f,.94,.095,.088,.48,l),u(t+m*(r-.035),n+p*.62,.536,.065,.42,.145,m===1?gi:13317159)}u(t+p*(r-.026),n,.335,.051,1.75,.143,vn),u(t+p*(r-.021),n,.52,.042,.49,.134,gi),Pn(i,t,n+p*.858,c,3.64,.071,vn)}Pn(i,t,n,c,1.08,1.08,gi),Pn(i,t,n,c+.003,.78,.257,gf),Pn(i,t,n,c+.003,.257,.78,gf)}function Pw(i,e){let{box:t}=i,{x:n,y:r,rx:s,ry:c,h:l,kind:u}=e,h=2*s,p=2*c,f=u==="roof",m=f?2319199:4478813;t(n,r,(l-.16)/2,h-.02,p-.06,l-.16,Aw),t(n,r,l-.15,h-.006,p-.01,.11,m),t(n,r,l-.05,h,p,.1,f?9349028:12040626);for(let g=1;g<h/2;g++)Pn(i,n-s+g*2,r,l,.016,p-.16,7634557);for(let g=-2;g<=2;g++)Pn(i,n,r+2.1*g,l,h-.12,.016,7568764);for(let g of[-1,1]){let x=r+g*(c-.074),b=n+g*s;Pn(i,n,x-g*.18,l,h-.22,.16,gi),Pn(i,n,x-g*1.45,l,h-.1,.075,gi),Pn(i,b-g*.145,r,l+.003,.28,p-.2,vn);for(let y=-15;y<=15;y++)t(b-g*.176,r+y*.348,l+.011,.29,.161,.003,Gl,.45,!1);for(let y of[-1,1])i.sign(l.toFixed(2)+" m",b+g*.005,r+y*3.4,l-.419,1.8,.38,[lr/2,g*lr/2,0],"#fff5d8","#28464c");if(i.sign(l.toFixed(2)+" m",n,x-g*.83,l+.016,2.14,.45,[0,0,-lr/2],"#f7f2d8","#395c60"),f)for(let y=-2;y<=2;y++){let v=n+2.34*y;t(v,x,1.174,2.17,.034,1.33,vn);for(let T=-1;T<=1;T++)t(v+T*.686,x+g*.024,1.18,.63,.04,1.18,mf);t(v,x+g*.047,1.46,2.13,.047,.05,vn)}else for(let y=-1;y<=1;y++){t(n+y*1.96,x,l*.37,.022,.017,l*.71,9997951);for(let v of[-1,1])i.rod(n+y*1.96+v*.79,x,l*.38,.046,.021,7761762,[lr/2,0,0])}}}function Iw(i,e){let{box:t}=i,{x:n,y:r,h:s,rx:c,ry:l,bay:u}=e,h=Tw(r),p=r-h*(l-.5),f=h===1?gf:2383975;t(n,r+h*.25,s/2-.08,2*c,2*l-.5,s-.16,14143679),t(n,r,s-.14,2*c,2*l,.28,vn),t(n,p,s-.64,2*c,.16,.73,f),t(n,p,.37,2*c,.09,.74,9539205);for(let m=0;m<4;m++){let g=n-5.47+m*3.64;t(g,p,2.04,3.41,.17,4.08,vn),t(g,p-h*.091,2,3.09,.078,3.93,7898761);for(let x=1;x<=8;x++)t(g,p-h*.139,x*.436,3.09,.028,.024,4872797);for(let x=-1;x<2;x++)t(g+x*.93,p-h*.15,2.85,.852,.041,.33,3098964);t(g,p-h*.23,4.18,3.58,.53,.117,vn),t(g,p-h*.466,4.09,.76,.056,.141,gi),t(g,p,4.98,3.4,.13,.72,mf),t(g,p-h*.093,4.98,.056,.034,.76,15458762);for(let x of[-1,1])t(g+x*1.7,p-h*.18,.57,.123,.296,1.14,Gl)}for(let m of[-1,1]){let g=n+m*(c-.17);t(g,r,.4,.135,2*l,.8,9539205);for(let x=-1;x<=1;x++)t(g,r+x*2.4,3.3,.17,1.96,2.51,gi),t(g+m*.098,r+x*2.4,3.3,.06,1.8,2.34,mf),t(g+m*.13,r+x*2.4,3.82,.06,1.87,.086,gi)}i.sign((h===1?"RESCUE  ":"SERVICE  ")+"0"+u,n,p-h*.087,s-.64,4.08,.54,Cw(h),"#fff9e7",h===1?"#ae4c36":"#246067")}function Dw(i,e){let{x:t,y:n,h:r}=e,{rod:s,box:c}=i;s(t,n,r*.5,.079,r,vn),s(t,n,.41,.186,.82,Gl),s(t,n,.1,.215,.2,vn),c(t,n,r-.27,.32,.31,.52,vn),c(t,n,r-.09,1.34,.39,.18,vn);for(let l of[-1,1])c(t+l*.421,n,r-.191,.431,.34,.04,gi)}function tg(i,e){cr(i,0,0,0,185,19.8,7502459);for(let t of[-1,1]){cr(i,0,13.2*t,0,185,6.6,13025976);for(let n=-29;n<=29;n++){let r=3*n;Pn(i,r,13.2*t,0,.022,6.57,8949127),Pn(i,r,7.95*t,0,.069,3.74,15656395),Pn(i,r,4.25*t,0,1.51,.076,gi)}for(let n of[5.88,6.04])Pn(i,0,n*t,0,184,.064,Gl);Pn(i,0,9.77*t,0,184,.094,gi)}for(let t of e.obstacles)t.kind==="hall"?Iw(i,t):t.kind==="tree"?i.tree(t.x,t.y,0,t.h,t.variant):t.kind==="car"?Rw(i,t):t.kind==="stone"?zl(i,t):t.kind==="lamp"?Dw(i,t):Pw(i,t)}var _f={track:"Test track",village:"Millbrook",valley:"Rock Valley",ridge:"Alpine ridge",slalom:"Pylon slalom",steps:"Steps",pavers:"Pavers",crossing:"Roof crossing"},{sin:Kt,cos:ig,min:rg,max:sg,abs:Wl,floor:ng}=Math,ss=i=>(i=rg(1,sg(0,i)),i*i*(3-2*i)),vf=(i,e)=>ss((sg(Wl(i),Wl(e))-3.5)/5);function Fw(i){return i==="valley"?(e,t)=>vf(e,t)*(.55*Kt(.153*e+.073*t)+.15*Kt(.39*e+.19*t)+.08*ig(.87*t)+.08*Kt(.85*e-.91*t)+1.25*ss((Wl(t-1.8*Kt(.12*e))-4.8)/12)):i==="ridge"?(e,t)=>vf(e,t)*(1.42*Kt(e*.15+.08*t)+.51*Kt(t*.19+e*.06)+.24*Kt(.32*e-.42*t)+.13*Kt(.71*e+.21*t)):i==="steps"?(e,t)=>{let n=0;for(let r=0;r<8;r++){let s=6+2.5*r;n+=ss((e-s)/.5)-ss((e-s-24)/.5)+ss((e-s-48)/.5)-ss((e-s-72)/.5)}return .13*n}:i==="pavers"?(e,t)=>{let n=ng(t/2),r=e-(n&1?1.5:0),s=ng(r/3),c=r-3*s,l=t-2*n;return vf(e,t)*(.026+(.09+.035*Kt(.77*s-n))*Kt(3.27*s+87.31*n)+.067*Kt(.33*s+.65*n))*ss(rg(c,l,3-c,2-l)*2)}:()=>0}function Lw(i,e){let t=[],n=(r,s,c,l,u,h,p={})=>{let f=e(s,c);t.push({x:s,y:c,rx:l,ry:u,z:f,h,kind:r,...p})};if(i==="crossing"&&eg(n),i==="village"){let r=[12866873,4618636,15384662,7243864,13882824];for(let s of[-1,1])for(let c=-4;c<=7;c++){let l=c*10+(c%2?1:-1);[20,60,-20].some(u=>Wl(l-u)<7)||(n("house",l,s*15.4,4.09,4.58,5.81,{wall:[15850432,11781308,10204091,14267548,15325613][(c+8+s)%5],roof:(c+s)%3===0?11426108:5465713}),n("tree",l+3,s*9.8,.19,.19,4.6,{season:(c+5+s)%3}))}for(let[s,c]of[-24,-10,4,12,26,42,52,71].entries())n("car",c,(s%2?1:-1)*5.16,2.17,.89,1.45,{paint:r[s%r.length]});for(let[s,c]of[-7,0,7,12,24,33,38,53].entries())n("person",c,(s%3===0?1:-1)*7.65,.45,.34,1.86,{shirt:r[(s+2)%5]});for(let[s,c]of[-12,12,28,50,69].entries())n("lamp",c,(s%2?-1:1)*6.85,.105,.105,5.55);n("drum",38,1.65,1,1,3)}if(i==="ridge"||i==="valley"){let r=i==="valley";for(let s=-6;s<=12;s++)for(let c of[-1,1]){let l=6.2*s+1.25*Kt(s*91+c*5),u=c*(9.8+1.8*Kt(34*s+c))+1.3*Kt(.11*l),h=(r?5:1.7)*(1+.54*Kt(s*16+c*4));(r||s%3!==1)&&n("crag",l,u,2.85+.55*ig(s),2.12+.3*Kt(s),h),!r&&s%2===0&&n("pine",l+2.2,u+c*2.7,.29,.29,7+2*Kt(s+c))}for(let[s,c,l,u]of[[-12,2,2],[36,1.5,2.1],[48,-2.2,r?.85:1.35,r],[66,.5,2.8]])n(u?"stone":"crag",s,c,1.45,1.28,l);r&&(n("stone",55.5,-2.9,1.12,.87,.5),n("stone",62,-2.9,1.32,1.04,.63))}if(i==="slalom")for(let r=-4;r<=9;r++){let s=r*9.15+1,c=r>3?2.7*Kt(r*1.61):5.8*(r%2?1:-1);n("pylon",s,c,.62,.62,2.8,{id:r+5}),r>3&&n("pylon",s,c>0?6.7:-6.7,.62,.62,2.8,{id:r+5})}if(i==="steps"||i==="pavers"||i==="slalom")for(let r=-2;r<=5;r++)for(let s of[-1,1])n("rail",r*15,s*9.2,7.51,.13,.85);return t}function iC(i="track",e=!1){if(!Object.hasOwn(_f,i))throw Error("Unknown course "+i);let t=Fw(i),n=Lw(i,t);e&&i==="village"&&(n.find(l=>l.kind==="car"&&l.x===26).x=31);let r=["track","village","slalom","crossing"].includes(i),s={key:i,narrow:e,label:_f[i],flat:r,height:t,obstacles:n},c={...s,obstacles:Bm({...s,obstacles:n.map(l=>({...l}))})};return c.mount=l=>{let u=new li;u.name=_f[i],l.add(u);let h=Hm(u,i),{sun:p,horizon:f}=Gm(l,u,i,h);Wm(h,c),i==="track"?Xm(h,s):i==="village"?qm(h,s):i==="crossing"?tg(h,s):i==="ridge"||i==="valley"?Qm(h,s):Ym(h,s),h.flush();function m(v=0,T=0){f.position.set(v*.98,T*.98,0),p.target.position.set(v,T,0),p.position.set(v-7,T-10,16)}m();let g=l.fog,x=l.background,b={cloud:new Je(662309),map:new Je(1058096)},y="";return m.layer=v=>{if(y===v)return;y=v;let T=v==="world";for(let w of u.children)!w.isLight&&w!==p.target&&(w.visible=T);l.fog=T?g:null,l.background=T?x:b[v]},m.dispose=()=>{u.removeFromParent();let v=new Set,T=new Set;u.traverse(w=>{w.material&&v.add(w.material),w.geometry&&T.add(w.geometry),w.isInstancedMesh&&w.dispose()});for(let w of T)w.dispose();for(let w of v)w.map?.dispose(),w.dispose();p.shadow.dispose()},m},c}export{_t as a,bi as b,qn as c,Mt as d,Xn as e,Si as f,ti as g,Fa as h,Mi as i,ho as j,ut as k,hn as l,un as m,uh as n,fh as o,Xi as p,mh as q,od as r,Na as s,yh as t,gd as u,xd as v,ls as w,ur as x,uo as y,Bw as z,fd as A,Jt as B,zr as C,Ga as D,Qy as E,Dh as F,Ss as G,Wd as H,Xd as I,EE as J,yp as K,cn as L,wn as M,rx as N,Kn as O,K as P,Dt as Q,an as R,Je as S,ui as T,An as U,lt as V,zt as W,kt as X,br as Y,Sn as Z,li as _,lu as $,Go as aa,Ec as ba,uu as ca,fu as da,Zr as ea,du as fa,jo as ga,pu as ha,mu as ia,di as ja,_u as ka,Ul as la,Dm as ma,_f as na,iC as oa};
/*! Bundled license information:

three/build/three.core.js:
three/build/three.module.js:
  (**
   * @license
   * Copyright 2010-2025 Three.js Authors
   * SPDX-License-Identifier: MIT
   *)
*/

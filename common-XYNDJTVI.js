var{abs:Bi,sin:no,cos:io,hypot:xw,min:Fr,max:ba,PI:Qf,sqrt:Jf,atan2:Sa,acos:ey}=Math,Sw=Qf*2,Tt=.002,or=3.1,It=.052,rs=.32,zi=2.04,yi=1.71,Qn=2.53,Ma=["L1","L2","L3","L4","R4","R3","R2","R1"],xi=[2600,10500,6800,3200],ed=[30,240,120,60],ro=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],gt=(i,e,t)=>ba(e,Fr(t,i)),wn=i=>[0,1,2,3,4,5,6,7].filter(e=>i>>e&1),En=Ma.map((i,e)=>(e+.5)*Qf/4),nh=En.map(io),ih=En.map(no);function Lr(i,e,t,n,r,o=0){let c=e*nh[i]+t*ih[i]-rs,l=t*nh[i]-e*ih[i],u=Jf(c*c+l*l),h=gt(.07+.52*(u-2.85),-.64,1.1),p=-Jf(Qn*Qn-h*h),d=u-h,m=n-p,g=(d*d+m*m-zi*zi-yi*yi)/(2*zi*yi),x=-ey(gt(g,-.998,.998)),b=Sa(m,d)-Sa(yi*no(x),zi+yi*io(x));return r[o]=Sa(l,c),r[o+1]=b,r[o+2]=x,r[o+3]=Sa(p,h)-b-x,Fr(1-g,.95-Bi(r[o]))}function oh(i,e=0){let t=1/0;for(let n=0;n<4;n++)t=Fr(t,i[e+n]-ro[n][0],ro[n][1]-i[e+n]);return t}var rh=()=>0,sh='<geom type="plane" size="0 0 .1"/>',th=new WeakMap;function jf(i){if(!i||typeof i!="object")return{height:rh,ground:sh,obstacles:"",asset:""};if(th.has(i))return th.get(i);let e={key:i.key,ground:sh,asset:"",height:rh},t=(n,r)=>i.height(n,r);if(i.height&&!["track","flat","village","slalom"].includes(i.key)){let c=new Float32Array(519841),l=0,u=0;for(let h=0;h<721;h++)for(let p=0;p<721;p++){let d=t(p*.25-90,h*.25-90);if(!Number.isFinite(d))throw Error("Invalid terrain height");c[h*721+p]=d,l=Fr(l,d),u=ba(u,d)}if(u-l>1e-5){let h=u-l;for(let p=0;p<c.length;p++)c[p]=(c[p]-l)/h;e.asset='<hfield name="terrain" size="'+[90,90,h,.4].join(" ")+'" nrow="721" ncol="721"/>',e.ground='<geom type="hfield" hfield="terrain" pos="0 0 '+l+'"/>',e.init=p=>p.hfield_data.set(c),e.height=t,e.span=90,e.spacing=.25}}return e.surfaceKinds=["ground",...(i.obstacles||[]).map(n=>n.kind||"solid")],e.obstacles=(i.obstacles||[]).map(({x:n,y:r,rx:o,ry:c,z:l,h:u})=>{let h=l??(i.height?t(n,r):0);if(![n,r,o,c,h,u].every(Number.isFinite)||Fr(o,c,u)<=0)throw Error("Invalid obstacle");return'<geom type="box" size="'+[o,c,u/2].join(" ")+'" pos="'+[n,r,h+u/2].join(" ")+'"/>'}).join(""),th.set(i,e),e}function Kf(i,e,t){let n=Ma[i],r=(o,c,l)=>'<joint name="'+n+o+'" axis="'+c+'" range="'+l+'" armature="'+(e?0:t[o])+'" damping="'+(e?12:30)+'"/>';return'<body name="'+n+'" '+(e?"":'pos="'+[rs*nh[i],rs*ih[i],0].join(" ")+'" euler="0 0 '+En[i]+'"')+">"+(e?"<freejoint/>":r(0,"0 0 1","-.95 .95")+r(1,"0 -1 0","-.60 2.05"))+'<geom type="capsule" size=".035" fromto="0 0 0 2.04 0 0" mass="3.5"/><geom type="sphere" size=".066" pos="2.04 0 0" mass="3.25"/><body pos="2.04 0 0">'+r(2,"0 -1 0","-2.95 -.11")+'<geom type="capsule" size=".023" fromto="0 0 0 1.71 0 0" mass="3"/><geom type="sphere" size=".051" pos="1.71 0 0" mass="2.5"/><body pos="1.71 0 0">'+r(3,"0 -1 0","-2.80 .75")+'<geom type="capsule" size=".016" fromto="0 0 0 2.47 0 0" mass="2.5"/><geom name="pad'+i+'" type="sphere" size=".052" pos="2.53 0 0" mass=".875"/></body></body></body>'}function ty(i,e=0,t=ed,n={}){let r=wn(i),o=wn(e);return typeof n=="string"&&(n={ground:n}),`<mujoco model="Opilio 10"><compiler angle="radian" autolimits="true"/>
 <option timestep=".002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="5" iterations="36"/>
 <default><geom condim="3" friction=".85 .004 .0001" solref=".032 1" solimp=".85 .96 .006"/></default>
 <asset>${n.asset||""}</asset>
 <worldbody>${n.ground||sh}
 <body name="hull" pos="0 0 3.1"><freejoint/><geom type="ellipsoid" size=".395 .335 .185" mass="123.75"/><geom type="sphere" size=".052" pos="0 0 -.275" mass="1.25"/>
 ${r.map(c=>Kf(c,!1,t)).join("")}</body>
 ${o.map(c=>Kf(c,!0,t)).join("")}${n.obstacles||""}</worldbody>
 <contact>${o.map(c=>'<exclude body1="hull" body2="'+Ma[c]+'"/>').join("")}</contact>
 <actuator>${r.map(c=>xi.map((l,u)=>'<motor joint="'+Ma[c]+u+'" ctrlrange="-'+l+" "+l+'"/>').join("")).join("")}</actuator>
 </mujoco>`}var ny=new Set(["car","stone","slab","roof","step"]),iy=["upper link","upper hinge","middle link","lower hinge","lower link","pad"],ry=i=>({i,stillSince:null,settled:!1,links:[0,1,2].map(()=>({pos:[0,0,0],quat:[1,0,0,0]}))}),wa=class i{constructor(e,t=255,n=En.map(o=>[3.17*io(o),3.17*no(o)]),r={}){this.M=e,this.q=new Float64Array(39),this.v=new Float64Array(38),this.u=new Float64Array(32),this.fz=new Float64Array(8),this.fit=Array.from({length:8},()=>[0,0,0]),this.t=0,this.loose=0,this.clip=this.contacts=0,this.fault="",this.arm=r.arm||ed,this.scale=r.scale||1,this.world=r.world&&Array.isArray(r.world.obstacles)?jf(r.world):r.world??jf(r.course),this.height=this.world.height||rh;let o=r.x??0,c=r.y??0,l=r.z??or+this.height(o,c),u=r.yaw??0,h=io(u),p=no(u);this.q.set([o,c,l,io(u/2),0,0,no(u/2)]);for(let d=0;d<8;d++){let[m,g]=n[d],x=this.height(o+h*m-p*g,c+p*m+h*g);Lr(d,m,g,It+x-l,this.q,7+d*4)}this.workPositive=this.workNegative=this.absPower=this.violationTime=this.torque2Integral=this.jointViolation=0,this.jointMargin=1/0,this.buf=new e.DoubleBuffer(6);try{this.build(t)}catch(d){throw i.prototype.destroy.call(this),d}}build(e){let{M:t,m:n,d:r,q:o,v:c}=this,l={},u=this.debris||[];if(n){t.mj_forward(n,r);for(let d of this.debris)l[d.i]=[r.qpos.slice(d.b,d.b+9),r.qvel.slice(d.c,d.c+8)];for(let d=0;d<this.active.length;d++){let m=this.active[d];if(e>>m&1)continue;let g=2+3*d;t.mj_objectVelocity(n,r,t.mjtObj.mjOBJ_XBODY.value,g,this.buf,0);let[x,b,y,v,T,E]=this.buf.GetView(),M=r.xmat,P=g*9;l[m]=[[...r.xpos.slice(3*g,3*g+3),...r.xquat.slice(4*g,4*g+4),o[9+m*4],o[10+m*4]],[v,T,E,...[0,1,2].map(C=>x*M[P+C]+b*M[P+C+3]+y*M[P+C+6]),c[8+m*4],c[9+m*4]]],this.loose|=1<<m}}this.src=ty(e,this.loose,this.arm,this.world);let h=this.m=t.MjModel.from_xml_string(this.src);this.world.init?.(h);let p=this.d=new t.MjData(h);this.mask=e,this.active=wn(e),this.mass=125+15.625*this.active.length,p.qpos.set(o.subarray(0,7)),p.qvel.set(c.subarray(0,6)),p.time=this.t,this.hullGeom=h.geom_bodyid.indexOf(1),this.pad=new Int16Array(h.ngeom).fill(-1),this.bgeom=this.hullGeom+2+6*this.active.length,this.endGeom=this.bgeom+6*wn(this.loose).length,this.active.forEach((d,m)=>{p.qpos.set(o.subarray(7+4*d,11+4*d),7+4*m),p.qvel.set(c.subarray(6+4*d,10+4*d),6+4*m),this.pad[this.hullGeom+7+6*m]=d}),this.debris=wn(this.loose).map((d,m)=>{let g=u.find(b=>b.i===d)||ry(d),x=this.active.length;return g.root=2+3*(x+m),g.b=7+4*x+9*m,g.c=6+4*x+8*m,p.qpos.set(l[d][0],g.b),p.qvel.set(l[d][1],g.c),g}),n&&(r.delete(),n.delete()),t.mj_forward(h,p),this.read()}detach(e){this.detachMask(this.mask&~(1<<e))}detachMask(e){(e&this.mask)!==this.mask&&(this.build(e&this.mask),this.u.fill(0))}updateDebris(){let e=this.d.qvel;for(let t of this.debris){if(t.settled)continue;let n=t.c,r=t.grounded&&!t.touching;for(let o=0;o<8;o++)if(Bi(e[n+o])>(o<3?.06:.16)){r=!1;break}r?(t.stillSince??=this.t,this.t-t.stillSince>=.35&&(t.settled=!0)):t.stillSince=null}}collision(e,t,n,r,o=!1){let c=e-this.hullGeom-2,l={leg:c<0?-1:this.active[Math.floor(c/6)],part:c<0?"hull":iy[c%6],id:t,kind:n,reason:r,time:this.t};n==="debris"&&(this.debrisStrike??=l),n==="walker"&&(this.selfStrike??=l),!o&&(this.strike??=l,this.fault=this.strike.reason)}contact(e,t){let n=e.geom1,r=e.geom2,o=n>=this.hullGeom&&n<this.bgeom,c=o?n:r,l=o?r:n;if(c<this.hullGeom||c>=this.bgeom){if(!this.debris.length)return;let x=n>=this.bgeom?this.debris[Math.floor((n-this.bgeom)/6)]:null,b=r>=this.bgeom?this.debris[Math.floor((r-this.bgeom)/6)]:null;x&&(r<this.hullGeom||b?.settled)&&e.frame[2]<-.25&&(x.grounded=!0),b&&(n<this.hullGeom||x?.settled)&&e.frame[2]>.25&&(b.grounded=!0);return}if(l>=this.bgeom){let x=this.debris[Math.floor((l-this.bgeom)/6)];return x.touching=!0,this.collision(c,l,"debris","Debris strike",!x.settled)}if(l>=this.hullGeom)return this.collision(c,l,"walker","Leg collision");let u=l===0?"ground":this.world.surfaceKinds?.[l]||"solid",h=this.pad[c];if(h<0)return this.collision(c,l,u,"Body strike");let p=o?-e.frame[2]:e.frame[2];if(l===0){if(p<.75&&Bi(e.dist)<1e-12)return;this.groundMask|=1<<h,p>=.75&&(this.soleMask|=1<<h)}else{if(this.obstacleMask|=1<<h,!ny.has(u))return this.collision(c,l,u,"Unsafe footing");let[x,b,y]=this.fit[h],v=l*3,T=this.d.geom_xpos,E=this.m.geom_size,M=T[v+2]+E[v+2];if(p<.999||Bi(y-It-M)>.023)return this.collision(c,l,u,"Pad side strike");if(Fr(E[v]-Bi(T[v]-x),E[v+1]-Bi(T[v+1]-b))<It+.04)return this.collision(c,l,u,"Pad at edge");if(this.t===0&&!this.survey&&Bi(e.dist)<1e-9)return;let P=this.survey?.patchAt(x,b,It+.025);if(!P||P.id!==l||Bi(P.z-M)>.001||!this.crossing?.allowed?.has(P))return this.collision(c,l,u,"Unverified footing")}this.contacts|=1<<h,this.M.mj_contactForce(this.m,this.d,t,this.buf);let d=this.buf.GetView(),m=e.frame,g=d[0]*m[2]+d[1]*m[5]+d[2]*m[8];this.fz[h]+=o?-g:g}read(){let{q:e,v:t,d:n,active:r}=this,o=n.qpos,c=n.qvel,l=n.geom_xpos;for(let h=0;h<7;h++)e[h]=o[h];for(let h=0;h<6;h++)t[h]=c[h];let u=1/0;for(let h=0;h<r.length;h++){let p=r[h],d=3*(this.hullGeom+7+6*h),m=this.fit[p];m[0]=l[d],m[1]=l[d+1],m[2]=l[d+2];for(let g=0;g<4;g++)e[7+4*p+g]=o[7+4*h+g],t[6+4*p+g]=c[6+4*h+g];u=Fr(u,oh(e,7+4*p))}this.jointMargin=u,this.jointViolation=ba(this.jointViolation,-u),this.contacts=this.obstacleMask=this.groundMask=this.soleMask=0,this.fz.fill(0),this.strike=this.debrisStrike=this.selfStrike=null;for(let h of this.debris)h.grounded=h.touching=!1;if(n.ncon){let h=n.contact;try{for(let d=0;d<n.ncon;d++){let m=h.get(d);try{this.contact(m,d)}finally{m.delete()}}}finally{h.delete()}let p=this.groundMask&~this.soleMask;for(let d=0;d<r.length;d++){let m=r[d];p>>m&1?(this.collision(this.hullGeom+7+6*d,0,"ground","Pad side strike"),this.contacts&=~(1<<m),this.fz[m]=0):this.fz[m]=ba(0,this.fz[m])}}if(this.debris.length){this.updateDebris();let h=n.xpos,p=n.xquat;for(let d of this.debris)for(let m=0;m<3;m++){let g=d.root+m,x=d.links[m];for(let b=0;b<3;b++)x.pos[b]=h[3*g+b];for(let b=0;b<4;b++)x.quat[b]=p[4*g+b]}}}physics(){let{M:e,m:t,d:n,q:r,active:o}=this;e.mj_step(t,n),e.mj_rnePostConstraint(t,n);let c=n.qpos,l=n.actuator_force,u=0,h=0,p=0;for(let m=0;m<o.length;m++)for(let g=0;g<4;g++){let x=o[m],b=l[4*m+g],y=b*(c[7+4*m+g]-r[7+4*x+g]);y>0?u+=y:h-=y,p+=b*b}if(this.absPower=(u+h)/Tt,this.workPositive+=u,this.workNegative+=h,this.torque2Integral+=p*Tt,this.t+=Tt,this.read(),this.jointMargin<0&&(this.violationTime+=Tt),this.crossing){let m=0,g=0;for(let x of o)this.fz[x]>40&&(g+=this.fit[x][2]-It,m++);m>=2&&(this.supportDatum=g/m)}else this.supportDatum=void 0;let d=r[2]-(this.supportDatum??this.height(r[0],r[1]));Bi(n.time-this.t)>1e-6||!Number.isFinite(d)?this.fault="Solver reset":this.strike?this.fault=this.strike.reason:d<1.85||d>4.35?this.fault="Height limit":r[4]**2+r[5]**2>.0669872981&&(this.fault="Tilt limit")}destroy(){this.d?.delete(),this.m?.delete(),this.buf?.delete(),this.d=this.m=this.buf=null}};var td={pairs:.95,ripple:.9,wave:.45,crawl:.4},Ta=i=>Object.hasOwn(td,i),Aa=i=>i==="climb"||i==="precise",ah=i=>Ta(i)?td[i]:i==="climb"?.7:i==="precise"?.35:i==="strider"?1.5:1/0,Ea=(i,e=1/i.length)=>{let t=Array(8).fill(0);return i.forEach((n,r)=>t[n]=e*r),t},ww={climb:"Step over",precise:"Careful climb",pairs:"Classic pairs",ripple:"Classic ripple",wave:"Classic wave",crawl:"Classic crawl",stride:"Long stride",run:"Run",gallop:"Gallop",trot:"Diagonal trot",strider:"Tripod stride",bound:"Short bound"};function ch(i,e,t){let n=gt(4.22/Math.max(.2,t),.78,1);if(e<=5&&(i==="pairs"||i==="ripple"))return[1.72,.807,.105,0,1,.3];switch(i){case"climb":if(e===8)return[2.6,.54,.18,0,1,.3];case"precise":return[5,.77,.18,0,1,.3];case"pairs":return[1.86,.753,.115,0,1,.3];case"ripple":return[1.86,.764,.105,0,1,.3];case"wave":return[3.52,.876,.082,0,1,.3];case"crawl":return[3.68,.89,.07,0,1,.3];case"strider":return[1.5,.69,.11,0,3,.17];case"swing":return[1.26,.69,.19,.05,3,.19];case"stride":return[1.24,.47,.115,.02/(e<=4?.65:1),2,.14];case"trot":return[1.02,.485,.11,.02/(e<=4?.65:1),2,.135];case"gallop":return[.846*n,.4,.32,.145,1,.355];case"bound":return[.5432,.46,.12,.114,2,.135];default:return[.9108*n,.405,.32,.114,2,.135]}}function sy(i,e){return(i?[0,.5,0,.5,0,.5,0,.5]:[0,.5,.25,.75,0,.5,.25,.75]).map(n=>(1+n+.012-e)%1)}function nd(i,e,t,n,r={}){let o=wn(i),c=o.length,l=e.travel,[u,h,p,d,m,g]=ch(t,c,n);c<=4?d*=.65:c===5&&(d*=.85),u=r.T??u,p=r.lift??p,d=r.amp??d,h=r.duty??h;let x=[],b=(y,v,T=0,E=1,M=0)=>x.push({name:y,phase:v,duty:gt(h+T,.29,.94),T:u*E,lift:p,amp:d,freq:m,mid:g,penalty:M});if(c<3)return[{name:"Hold",phase:Array(8).fill(0),duty:1,T:.64,lift:0,amp:0,freq:1,mid:0,penalty:0}];if(Aa(t)){let y=t==="climb"&&c===8;b(y?"High step \xB7 fours":"High step \xB7 pairs",sy(y,h))}else if(t==="pairs"&&c>5)b("Opposite pairs",[0,.5,.25,.75,0,.5,.25,.75]);else if(t==="wave")b("Single wave",Ea(o));else if(t==="ripple"||t==="crawl"||t==="pairs"){let y=Math.ceil(c/2),v=[];for(let T=0;T<y;T++)v.push(o[T]),T+y<c&&v.push(o[T+y]);b(t==="crawl"?"Crawl and settle":t==="pairs"?"Split pairs":"Staggered ripple",Ea(v))}else if(t==="strider"&&c===3){let y=o.findIndex(T=>i>>(T+3)%8&1&&i>>(T+5)%8&1),v=(Math.max(0,y)+2)%3;b("Rolling tripod",Ea(o.slice(v).concat(o.slice(0,v))))}else if(t==="bound")b("Synchronous",Array(8).fill(0));else if(t==="gallop"){let v=o.slice().sort((T,E)=>l[T][0]-l[E][0]).slice(Math.floor(c/2));for(let T of[!1,!0])for(let E of[!0,!1]){let M=Array(8).fill(0);for(let C of o){let O=v.includes(C),F=l[C][1]>0===(O||!T?E:!E);M[C]=O?F?.445:.315:F?.14:0}let P=Math.min(...o.map(C=>M[C]));for(let C of o)M[C]-=P;b((T?"Rotary":"Transverse")+(E?" L":" R"),M,0,1,T?.025:0)}}else if(t==="swing"||c===3){for(let[y,v]of[o,[o[0],...o.slice(1).reverse()]].entries())b(y?"Reverse arc":"Forward arc",Ea(v),0,1,.02*y);t!=="swing"&&b("Synchronous",Array(8).fill(0),0,1,.05)}else{let y=[];for(let T=1;T<i;T++){if((i&T)!==T||!(T>>o[0]&1)||Math.abs(c-2*wn(T).length)>1)continue;let E=0;for(let M of[T,i^T]){let P=0,C=0,O=wn(M);for(let F of O)P+=l[F][0],C+=l[F][1];E+=(P*P+C*C)/O.length**2}y.push({m:T,cost:E})}let v=y.sort((T,E)=>T.cost-E.cost);for(let T=0;T<Math.min(2,v.length);T++){let E=Array.from({length:8},(M,P)=>v[T].m>>P&1?0:.5);T===1&&v[T].cost>v[0].cost+1.4||(b(c===4?"Diagonal A\u2013B":t==="stride"?"Long exchange":"Alternating",E,0,1,T*.025),c===4&&b("Diagonal B\u2013A",E.map(M=>.5-M),0,1,.005),t!=="trot"&&b("Extended stance",E,.055,.96,.025))}}return x}var{cos:Vi,sin:Hi,min:nn,max:rn,abs:ar,hypot:hh,atan2:oy,ceil:id,PI:ay}=Math,cy=i=>oy(Hi(i),Vi(i)),ei=(i,e,t)=>i+(e-i)*t,ly=i=>i*i*i*(10+i*(-15+6*i)),lh=["upper link","middle link","shin","pad"],rd=[.069,.055,.025,It],hy=(i,e)=>hh(e[0]-i[0],e[1]-i[1]);function Ca(i,e,t,n,r=n){let o=0,c=1;for(let l=0;l<3;l++){let u=l===2?r:n,h=t.lo[l]-u,p=t.hi[l]+u,d=i[l],m=e[l]-d;if(ar(m)<1e-9){if(d<h||d>p)return!1;continue}let g=(h-d)/m,x=(p-d)/m;if(o=rn(o,nn(g,x)),c=nn(c,rn(g,x)),o>c)return!1}return!0}function uh(i,e,t,n,r){let o=En[i]+t,c=o+n[0],l=Vi(c),u=Hi(c),h=[e[0]+rs*Vi(o),e[1]+rs*Hi(o),e[2]],p=(g,x,b)=>[g[0]+x*Vi(b)*l,g[1]+x*Vi(b)*u,g[2]+x*Hi(b)],d=p(h,zi,n[1]),m=p(d,yi,n[1]+n[2]);return[h,d,m,p(m,Qn-.06,n[1]+n[2]+n[3]),r]}var sd=(i,e)=>({id:i.id,kind:i.kind,lo:[i.x0,i.y0,i.z0-.18],hi:[i.x1,i.y1,e?.z??i.z1+.14],top:e}),od=class{constructor(e){this.map=e,this.boxes=[],this.issue=null,this.avoided=0}scan(e){let t=this.map;this.boxes=[],this.issue=null;let n=new Map(t.patches.map(r=>[r.id,r]));for(let r of t.volumes.values()){if(r.x1<e.q[0]-27||r.x0>e.q[0]+27||r.y1<e.q[1]-27||r.y0>e.q[1]+27)continue;let o=sd(r,n.get(r.id));o.top&&(o.lo[2]=nn(o.lo[2],t.height(r.x0,r.y0)-.1)),this.boxes.push(o)}this.loose=[],this.fallen=[];for(let r of t.scatter.values()){let o=sd(r);o.hi[2]=r.z1+.035,this.fallen.push(o),r.settled&&(this.loose.push(o),o.hi[2]>t.height(r.x0,r.y0)+.48&&this.boxes.push(o))}this.crossing=e.crossing}region(e,t=5.5){let n=e[0],r=e[1];return this.boxes.filter(o=>o.lo[0]<n+t&&o.hi[0]>n-t&&o.lo[1]<r+t&&o.hi[1]>r-t)}hit(e,t,n,r=null){let o=t[4];for(let c of n){let[l,u,h]=c.lo,[p,d,m]=c.hi,g=c.id<0,x=g?.037:c.top?.055:.135,b=c.top&&this.crossing?.allowed.has(c.top);for(let y=0;y<4;y++){let v=t[y===3?4:y],T=t[y+1],E=rd[y]+x;if(nn(v[0],T[0])>p+E||rn(v[0],T[0])<l-E||nn(v[1],T[1])>d+E||rn(v[1],T[1])<u-E||nn(v[2],T[2])>m+E||rn(v[2],T[2])<h-E)continue;let M=b&&y>=2?y===3?It+.018:.043:E;if(Ca(v,T,c,E,M)&&!(y===3&&b&&o[2]>=m+It-.012&&this.map.patchAt(o[0],o[1],.095)===c.top))return{leg:e,part:lh[y],box:c}}if(r)for(let y=0;y<3;y++){let v=r[y],T=r[y+1],E=t[y],M=t[y+1],P=rd[y]+.04;if(nn(v[0],T[0],E[0],M[0])>p+P||rn(v[0],T[0],E[0],M[0])<l-P||nn(v[1],T[1],E[1],M[1])>d+P||rn(v[1],T[1],E[1],M[1])<u-P||nn(v[2],T[2],E[2],M[2])>m+P||rn(v[2],T[2],E[2],M[2])<h-P)continue;let C=rn(ar(v[0]-E[0]),ar(v[1]-E[1]),ar(v[2]-E[2]),ar(T[0]-M[0]),ar(T[1]-M[1]),ar(T[2]-M[2])),O=id(C/.08);for(let F=1;F<O;F++){let R=F/O,A=[ei(v[0],E[0],R),ei(v[1],E[1],R),ei(v[2],E[2],R)],B=[ei(T[0],M[0],R),ei(T[1],M[1],R),ei(T[2],M[2],R)];if(Ca(A,B,c,P))return{leg:e,part:lh[y],box:c}}}if(r)for(let y=0;y<5;y++){let v=r[y],T=t[y],E=[.07,.07,.054,.026,It][y];if(!(nn(v[2],T[2])>m+E+.026||!Ca(v,T,c,E+.03,E+.012))&&!(y===4&&b&&nn(v[2],T[2])>=m+It-.012&&this.map.patchAt(v[0],v[1],.095)===c.top&&this.map.patchAt(T[0],T[1],.095)===c.top))return{leg:e,part:lh[nn(y,3)],box:c}}}return null}flight(e,t,n){let r=this.region(e.q),o=this.loose||[];if(this.fallen.length){let h=e.q[0]-e.X,p=e.q[1]-e.Y,d=n.from[0]+h,m=n.from[1]+p,g=n.end[0]-n.from[0],x=n.end[1]-n.from[1];for(let b of this.fallen){let y=.5*(b.lo[0]+b.hi[0])-d,v=.5*(b.lo[1]+b.hi[1])-m,T=gt((g*y+x*v)/rn(1e-4,g*g+x*x),0,1);if((y-T*g)**2+(v-T*x)**2<.34**2&&b.hi[2]<rn(n.from[2],n.end[2])+.5){n.lift=rn(n.lift,.23);break}}}if(!o.length)return this.testFlight(e,t,n,r);let c=r.concat(o),l=this.testFlight(e,t,n,c);if(!l||l.box.id>0)return l;let u=n.lift;for(let h of[u+.12,u+.24])if(n.lift=h,l=this.testFlight(e,t,n,c),!l)return null;return n.lift=u,l}testFlight(e,t,n,r){if(!r.length)return null;let o=null,c=e.q[0]-e.X,l=e.q[1]-e.Y;for(let u=0;u<=20;u++){let h=u/20,p=n.dur*h,d=ad(n,h);d[0]+=c,d[1]+=l;let m=[e.q[0]+p*e.vx,e.q[1]+p*e.vy,e.zbase],g=cd(t,d,m,e.ang+p*e.rotSpeed),x=this.hit(t,g,r,o);if(x)return x;o=g}return null}predict(e,t,n,r){if(!this.boxes.length||t.length<2||!e.p||!e.active.length)return null;let o=e.p,c=o.T*(1-o.duty),l=nn(e.cap,r),[u,h]=e.q;if(l<.01&&hh(e.vx,e.vy)<.1&&ar(e.rotSpeed)<.01)return null;let p=rn(.18,l,hh(e.vx,e.vy)),d=nn(15,rn(4.6,p*p/2.9+2.9)),m=nn(5.5,rn(1.4,d/p)),g=this.region(e.q,d+5.7);if(!g.length)return null;let x=M=>e.ang+gt(cy((e.aimYaw??e.heading)-e.ang),-.39*M,.39*M),b=M=>{let P=l*M,C=nn(.26,M)*rn(0,1-M*.55);for(let O=1;O<t.length;O++){let F=t[O-1],R=t[O],A=hy(F,R);if(P<=A&&A>1e-6)return[ei(F[0],R[0],P/A)+C*(e.vx-l*Vi(n)),ei(F[1],R[1],P/A)+C*(e.vy-l*Hi(n))];P-=A}return t.at(-1).slice()},y=[],v=[],T=[u-e.X,h-e.Y];for(let M of e.active){let P=e.air[M],C=(o.phase[M]+o.duty-e.phase+1)%1*o.T;C>o.T-.0021&&!P&&(C=0);let O=F=>[F[0]+T[0],F[1]+T[1],F[2]];P&&(P={...P,start:P.start-e.t,from:O(P.from),end:O(P.end)},C<P.start+P.dur&&(C+=o.T)),y[M]={foot:e.fit[M].slice(),lift:C,a:P}}let E=id(m/nn(.085,rn(.023,c/8)));for(let M=0;M<=E;M++){let P=m*M/E,C=b(P),O=x(P);C[2]=M===0?e.q[2]:or+this.map.height(C[0],C[1]);let F=g.filter(R=>R.lo[0]<C[0]+5.5&&R.hi[0]>C[0]-5.5&&R.lo[1]<C[1]+5.5&&R.hi[1]>C[1]-5.5);for(let R of F)if(Ca(C,C,R,.5,.43))return{leg:-1,part:"hull",box:R,body:C,t:P};for(let R of e.active){let A=y[R];if(A.a&&P>=A.a.start+A.a.dur&&(A.foot=A.a.end,A.a=null),!A.a&&P>=A.lift){let X=A.lift+c+.5*o.T*o.duty,Y=x(X),q=e.pose.body[R],$=b(X),H=$[0]+q[0]*Vi(Y)-q[1]*Hi(Y),K=$[1]+q[1]*Vi(Y)+q[0]*Hi(Y);A.a={from:A.foot,end:[H,K,this.map.height(H,K)+It],start:A.lift,dur:c,lift:o.lift},A.lift+=o.T}if(!F.length){v[R]=null;continue}let B=A.a?ad(A.a,gt((P-A.a.start)/A.a.dur,0,1)):A.foot,N=cd(R,B,C,O),G=this.hit(R,N,F,v[R]);if(G)return{...G,body:C,t:P};v[R]=N}}return null}};function ad(i,e){let t=ly(e);return[ei(i.from[0],i.end[0],t),ei(i.from[1],i.end[1],t),ei(i.from[2],i.end[2],t)+i.lift*Hi(ay*e)**2]}function cd(i,e,t,n){let r=e[0]-t[0],o=e[1]-t[1],c=Vi(n),l=Hi(n),u=[];return Lr(i,r*c+o*l,o*c-r*l,e[2]-t[2],u),uh(i,t,n,u,e)}var{sin:Xn,cos:Fn,min:Gi,max:Si,abs:so,ceil:Pw,hypot:ud,floor:os,atan2:Pa}=Math,ss=(i,e)=>ud(e[0]-i[0],e[1]-i[1]),fh=i=>(i=gt(i,0,1),i*i*i*(10+i*(-15+6*i))),uy=i=>Pa(Xn(i),Fn(i)),Ra=1.53,fd=[[0,0]];for(let i of[.15,.29,.44,.62,.82,1.02])for(let e=0;e<12;e++)fd.push([i*Fn(e*Math.PI/6),i*Xn(e*Math.PI/6)]);function oo(i,e,t){let{from:n,end:r,peak:o}=i,c=o-n[2],l=o-r[2],u=c>.36,h=l>.36,p=fh((e-(u?.26:.04))/(1-(u?.26:.04)-(h?.26:.04)));return t[0]=n[0]+p*(r[0]-n[0]),t[1]=n[1]+p*(r[1]-n[1]),t[2]=o-c*(1-fh(e/(u?.49:.51)))-l*fh((e-(h?.51:.49))/(h?.49:.51)),t}var ld=(i,e,t)=>os((e-i.origin)/i.cell)+i.size*os((t-i.origin)/i.cell);function fy(i,e){return ud(Si(0,i.x0-e.x1,e.x0-i.x1),Si(0,i.y0-e.y1,e.y0-i.y1))<.7}var hd=class{constructor(e){this.map=e,this.passable=new Uint8Array(e.size**2),this.preview=[],this.next=[],this.reason="",this.status="Surveying"}surfaces(e,t){this.clearance=e.clearance;let n=this.map,r=n.size,o=n.cell,{origin:c}=n,l=n.patches.filter(d=>Gi(d.x1-d.x0,d.y1-d.y0)>.44),u=new Set;for(let d of l){let m=n.height((d.x0+d.x1)*.5,(d.y0+d.y1)*.5);(e.tick===0&&e.active.filter(x=>{let b=e.fit[x];return so(b[2]-It-d.z)<.01&&n.patchAt(b[0],b[1],.12)===d}).length>=3||so(d.z-m)<=Ra||e.active.some(x=>e.fz[x]>40&&n.patchAt(...e.fit[x].slice(0,2),.04)===d))&&u.add(d)}let h=!0;for(;h;){h=!1;for(let d of l)if(!u.has(d)){for(let m of u)if(so(d.z-m.z)<=Ra&&fy(d,m)){u.add(d),h=!0;break}}}this.allowed=u,this.nearby=l.filter(d=>d.x1>e.q[0]-25&&d.x0<e.q[0]+25&&d.y1>e.q[1]-25&&d.y0<e.q[1]+25);let p=t.passable=this.passable;p.fill(0);for(let d of u){let m=Si(0,os((d.x0-c-.51)/o)),g=Gi(r-1,os((d.x1-c+.51)/o));for(let x=Si(0,os((d.y0-c-.51)/o)),b=Gi(r-1,os((d.y1-c+.51)/o));x<=b;x++)for(let y=m+x*r;y<=g+x*r;y++)n.rigid[y]&&n.top[y]<=d.z+.02&&!n.transient[y]&&(p[y]=1)}}check(e,t,n,r,o=null){let c=t[0]-n[0],l=t[1]-n[1],u=Fn(r),h=Xn(r),p=[];if(Lr(e,u*c+h*l,u*l-h*c,t[2]-n[2],p)<.045||oh(p)<.07)return!1;if(this.clearance){let y=uh(e,n,r,p,t.slice()),v=this.clearance.hit(e,y,this.local,o?.prev);if(o&&(o.prev=y),v)return this.lastHit=v,!1}let d=En[e]+r+p[0],m=p[1]+p[2]+p[3],g=-Xn(m)*Qn,x=-Fn(m)*Qn*Fn(d),b=-Fn(m)*Qn*Xn(d);for(let y of this.nearby){if(y.z<t[2]-.024)continue;let v=gt((y.z+.04-t[2])/g,0,1);for(let T=0;T<=4;T++){let E=t[0]+x*v*T*.25,M=t[1]+b*v*T*.25;if(E>=y.x0-.055&&E<=y.x1+.055&&M>=y.y0-.055&&M<=y.y1+.055)return!1}}return!0}choose(e,t,n,r,o,c,l,u){let h=this.map,p=[],d=[],m=null,g=1/0;for(let[x,b]of fd){let y=x*x+b*b;if(y>g+.02)break;let v=n[0]+x,T=n[1]+b,E=ld(h,v,T),M=h.patchAt(v,T,.155),P;if(M&&this.allowed.has(M))P=M.z;else if(h.terrain[E]&&!h.blocked(v,T,.165))P=h.height(v,T);else continue;let C=[v,T,P+It];if(so(C[2]-t[2])>Ra||ss(t,C)>2.98||!this.check(e,C,c,l+u)||!this.check(e,C,o,l+u))continue;let O=Si(t[2],C[2])+.165;for(let N=1;N<14;N++){let G=N/14,X=t[0]+G*(v-t[0]),Y=t[1]+G*(T-t[1]),q=ld(h,X,Y);if(h.occupied[q]&&!this.passable[q]){O=1/0;break}h.terrain[q]&&(O=Si(O,h.z[q]+It+.115)),h.occupied[q]&&(O=Si(O,h.top[q]+It+.135))}if(O-Gi(C[2],t[2])>Ra+.2)continue;let F={from:t,end:C,peak:O},R=!0,A={};for(let N=0;N<=16;N++){let G=N/16;oo(F,G,d);for(let X=0;X<3;X++)p[X]=r[X]+(o[X]-r[X])*G;if(!this.check(e,d,p,l+G*u,A)){R=!1;break}}if(!R)continue;let B=y+.008*so(P+It-t[2])+.04*Si(0,ss(t,C)-1.95)**2;B<g&&(m={i:e,from:t,to:C,peak:O,raised:!!M,kind:M?.kind,id:M?.id},g=B)}return m}forecast(e,t,n){let{p:r,active:o,phase:c}=e,l=r.T,u=l*(1-r.duty);this.preview=[],this.next=[],this.reason="",this.distance=0;let h=e.mode==="climb"&&e.mask===255,p=Gi(n,h?.7:.35);if(this.status="Flat approach",this.speed=p,o.length<6){this.status=this.reason="Need 6 legs",this.speed=0;return}if(t.length<2||p<.01){this.speed=0,this.status="Holding";return}let d=[],m=e.q[0]-e.X,g=e.q[1]-e.Y,x=e.dest.map((E,M)=>{let P=e.air[M]?.end||E;return[P[0]+m,P[1]+g,P[2]]}),b=E=>e.ang+gt(uy(e.heading-e.ang),-.22*E,.22*E),y=E=>{let M=p*E;for(let P=1;P<t.length;P++){let C=t[P-1],O=t[P],F=ss(C,O);if(F>=M&&F>1e-6)return[C[0]+M*(O[0]-C[0])/F,C[1]+M*(O[1]-C[1])/F];M-=F}return[...t.at(-1)]};for(let E of o){let M=(r.phase[E]+r.duty-c+1)%1*l;M>l-.0021&&!e.air[E]&&(M=0),e.air[E]&&M<e.air[E].start+e.air[E].dur-e.t&&(M+=l);for(let P=0;P<9&&P*l*p<13;P++)d.push([M+P*l,E])}d.sort((E,M)=>E[0]-M[0]);let v=()=>o.reduce((E,M)=>E+x[M][2]-It,0)/o.length;for(let E=0;E<d.length;){let M=d[E][0],P=[],C=M+u,O=C+.5*l*r.duty,F=y(M),R=y(C),A=y(M+l),B=y(O),N=b(O),G=or+v();this.local=this.clearance?.region(R,7),F.push(G),R.push(G),A.push(G);let X=!0;for(let[q,$]of[F,y(M+u/2),R])for(let H of this.nearby)q>=H.x0-.46&&q<=H.x1+.46&&$>=H.y0-.46&&$<=H.y1+.46&&H.z>G-.52&&(X=!1);let Y=new Set;do{let q=d[E++][1],$=e.pose.body[q],H=[B[0]+Fn(N)*$[0]-Xn(N)*$[1],B[1]+Xn(N)*$[0]+Fn(N)*$[1]],K=this.choose(q,x[q],H,F,R,A,b(M),b(C)-b(M));K?P.push(K):X=!1,Y.add(q)}while(E<d.length&&d[E][0]-M<1e-4);if(X){let q=[],$=P.map(re=>({from:re.from,end:re.to,peak:re.peak}));for(let re=0;re<=8&&X;re++)for(let ge=0;ge<P.length;ge++){let Ne=q[ge]=oo($[ge],re/8,q[ge]||[]);for(let qe=0;qe<ge;qe++)ss(q[qe],Ne)<.29&&(X=!1);for(let qe of o)!Y.has(qe)&&ss(x[qe],Ne)<.29&&(X=!1)}let H=[];for(let re of o)if(!Y.has(re)){let ge=x[re];this.check(re,ge,R,b(C))||(X=!1);for(let Ne of[.25,.5,.75]){let qe=y(M+Ne*u);qe.push(G),this.check(re,ge,qe,b(M+Ne*u))||(X=!1)}H.push(Pa(ge[1]-R[1],ge[0]-R[0]))}H.sort((re,ge)=>re-ge),Si(...H.map((re,ge)=>(H[ge+1]??H[0]+2*Math.PI)-re))>Math.PI-.03&&(X=!1)}if(!X){this.distance=M*p,this.speed=Gi(p,Math.sqrt(1.8*Si(0,this.distance-.11))),this.reason=this.speed<.01?"No safe step":"Checking ahead";break}for(let q of P)x[q.i]=q.to,q.time=M,this.next[q.i]??=q,q.path=Array.from({length:17},($,H)=>oo({from:q.from,end:q.to,peak:q.peak},H/16,[])),this.preview.push(q);this.distance=C*p}let T=this.preview.slice(0,8);T.some(E=>E.to[2]>E.from[2]+.24)?this.status="Stepping up":T.some(E=>E.to[2]<E.from[2]-.24)?this.status="Stepping down":T.some(E=>E.raised)&&(this.status="On top"),!this.speed&&this.reason&&(this.status=this.reason)}plan(e,t,n,r,o,c){let[l,u]=e.q,h=o,p=r?c.speed:n,d=r?t.route:[[l,u],[l+21*Fn(h),u+21*Xn(h)]];if(this.forecast(e,d,p),this.rerouted=!1,!this.reason||this.distance>3.15||d.length<2||p<.05||e.active.length<6)return;let m=E=>({preview:this.preview,next:this.next,status:this.status,speed:this.speed,reason:this.reason,distance:this.distance,route:E}),g=m(d),x=Pa(d[1][1]-u,d[1][0]-l),b=ss(d[0],d[1]),y=Gi(p,e.mode==="climb"&&e.mask===255?.7:.35);for(let E of r?[0,.85,-.85,1.7,-1.7]:[0]){let M=d;if(E){if(b<4.7)continue;let P=Gi(b*.48,3.8),C=[l+P*Fn(x)-E*Xn(x),u+P*Xn(x)+E*Fn(x)],O=Gi(b,P+3),F=[l+O*Fn(x)-E*Xn(x),u+O*Xn(x)+E*Fn(x)];if(!t.segment(d[0],C,3.36)||!t.segment(C,F,3.36)||!t.segment(F,d[1],3.36))continue;M=[d[0],C,F,...d.slice(1)]}if(this.forecast(e,M,E?y:y*.69),(this.distance>g.distance+.24||!this.reason&&g.reason)&&(g=m(M)),!g.reason||g.distance>6)break}let{route:v,...T}=g;Object.assign(this,T),v!==d&&(t.route=v,t.status="Foot detour",this.rerouted=!0,t.angle=c.angle=Pa(v[1][1]-u,v[1][0]-l)),this.reason&&this.distance<.4&&(this.speed=0),this.speed||(this.status="No safe step")}anchor(e,t){let n=this.next[t];if(!n)return null;let r=[n.to[0]+e.X-e.q[0],n.to[1]+e.Y-e.q[1],n.to[2]];return r.peak=n.peak,r}};var{sin:Mi,cos:Un,sqrt:hs,acos:dy,asin:dd,atan2:bi,min:qn,max:hn,abs:qt,PI:Ur}=Math,Wi=.32,co=2.04,as=1.71,pd=2.53,us=.052,dh=2*Ur,Da=.95,Ln=Array.from({length:8},(i,e)=>(e+.5)*Ur/4),$n=Ln.map(Un),Yn=Ln.map(Mi),py=i=>[0,1,2,3,4,5,6,7].filter(e=>i>>e&1),cs=(i,e,t)=>qn(t,hn(e,i)),wi=(i,e)=>hs(i*i+e*e),ls=i=>i-dh*Math.floor(i/dh+.5),my=i=>i*i*i*(10+i*(-15+6*i)),Ei=([i,e],t)=>[Un(t)*i-Mi(t)*e,Mi(t)*i+Un(t)*e],ph=(i,e)=>[i*Un(e),i*Mi(e)],md=(i,e)=>i*i+e*e,Ia=()=>new Float64Array(8),gy=(i,e)=>{if(!Number.isInteger(i)||i<0||i>255)throw Error("Attachment mask outside 0 through 255");let t=py(i),n=t.length,r=e.course??0,o=e.yaw??r,c=e.duty??(e.mode==="gallop"?.4:.44),l=e.period??(e.mode==="gallop"?.846:.88),u=e.speed??2.4,h=e.stride??qt(u)*l*c,p=e.height??3.1,d=e.heave??.12,m=e.lift??.18,g=e.reserve??.055;if(!Number.isFinite(r+o+h+c+p+d+m+g)||d<0||h<0||p<=0||c<=0||c>1||m<0||g<0||g>.45)throw Error("Invalid stance envelope");let x=(1-hs(1-4*hs((1-c)/30)))/2,b=.5+((1-c)*x-my(x))/c;return{active:t,n,mask:i,course:r,yaw:o,stride:h,duty:c,ext:b,height:p,heave:d,lift:m,reserve:g,range:_y(p,m,d,g)}};function lo(i,e){let t=cs(.07+.52*(i-2.85),-.64,1.1),n=-hs(pd*pd-t*t),r=i-t,o=e-n,c=(r*r+o*o-co*co-as*as)/(2*co*as),l=-dy(cs(c,-1,1)),u=bi(o,r)-bi(as*Mi(l),co+as*Un(l)),h=bi(n,t)-u-l,p=qn(u+.6,2.05-u,l+2.95,-.11-l,h+2.8,.75-h);return qt(c)>1&&(p=qn(p,1-qt(c))),{p:u,k:l,a:h,gap:p}}var ao=new Map;function _y(i,e,t,n){let r=[i,e,t,n].join("/");if(ao.has(r))return ao.get(r);let o=u=>{for(let h=0;h<9;h++)if(lo(u,us-i-t+(e+2*t)*h/8).gap<n+1e-4)return!1;return!0},c=u=>{let h=2.65,p=u;for(let d=0;d<17;d++){let m=.5*(h+p);o(m)?h=m:p=m}return h},l=o(2.65)?[c(.92),c(5.89)]:[1/0,-1/0];return ao.size>40&&ao.clear(),ao.set(r,l),l}function vy(i,e){let t=co*Un(e.p),n=as*Un(e.p+e.k),r=Un(e.p+e.k+e.a);return((1.75+3.25)*t+3*(t+.5*n)+2.5*(t+n)+2.5*(t+n+1.235*r)+.875*i)/15.625}function gd(i,e,t){let n=0,r=0;for(let o of i){let c=e[o][0]-Wi*$n[o],l=e[o][1]-Wi*Yn[o],u=wi(c,l),h=vy(u,lo(u,t))/u;n+=Wi*$n[o]+h*c,r+=Wi*Yn[o]+h*l}return[n/(8+i.length),r/(8+i.length)]}function yy(i){let{active:e,n:t,height:n}=i,r=[],o=dh/t,c=e.reduce((d,m,g)=>d+Ln[m]-g*o,0)/t,l=e.map((d,m)=>c+m*o),u=e.map((d,m)=>t===4?.5*(Ln[d]+Ln[e[(m+2)%4]]+(m>=2?Ur:-Ur)):Ln[d]);function h(d,m,g,x){let b=e.map((P,C)=>Ln[P]+g*((1-x)*u[C]+x*l[C]-Ln[P])),y=Ln.map(P=>ph(3.17,P)),v=Ia(),T=Ia(),E=0,M=0;for(let P=0;P<4;P++){for(let C=0;C<t;C++){let O=e[C];y[O]=[m*Un(b[C])+E,m*Mi(b[C])+M]}if(g===0)break;[E,M]=gd(e,y,us-n)}for(let P of e){let[C,O]=y[P],F=C*$n[P]+O*Yn[P]-Wi,R=O*$n[P]-C*Yn[P];v[P]=wi(F,R),T[P]=bi(R,F)}r.push({name:d,radii:v,angle:T})}if(i.supplied){let d=Ia(),m=Ia();for(let g of e){let[x,b]=i.supplied[g],y=x*$n[g]+b*Yn[g]-Wi,v=b*$n[g]-x*Yn[g];d[g]=wi(y,v),m[g]=bi(v,y)}return[{name:"current",radii:d,angle:m}]}let p=3.17-.04*(8-t);return h("radial",p,0,0),t>=3&&t<8&&(h("spread",p,1,1),h("balanced",p,.68,1),h("moderate",p,.4,1)),t===4&&(h("paired",p,1,0),h("paired wide",3.3,1,.33),h("paired even",p,1,.58)),r}function xy(i,e,t){let{active:n,range:[r,o],stride:c,ext:l,reserve:u}=i,h=Da-u,p=Mi(h),d=Un(h),m=c*l,g=Un(t),x=-Mi(t),b=Ln.map(M=>ph(3.17,M)),y=1/0,v=1/0,T=0,E=0;for(let M of n){let P=g*$n[M]+x*Yn[M],C=x*$n[M]-g*Yn[M],O=e.radii[M],F=qt(p*P+d*C),R=qt(p*P-d*C),A=e.angle[M],B=dd(cs((m+.018)*F/O,0,1))-h,N=h-dd(cs((m+.018)*R/O,0,1)),G=i.supplied?A:B<N?cs(A,B,N):0;E+=(G-A)**2;let X=Un(G)*O,Y=Mi(G)*O,q=X*P+Y*C,$=X*C-Y*P,H=qt(q);v=qn(v,Da-qt(bi(Y+m*C,X+m*P)),Da-qt(bi(Y-m*C,X-m*P))),y=qn(y,(p*X+d*Y)/hn(1e-10,F),(p*X-d*Y)/hn(1e-10,R)),O<r||O>o?y=-1:(y=qn(y,hs(hn(0,o*o-$*$))-H),qt($)<r&&(y=qn(y,H-hs(r*r-$*$)))),b[M]=[(X+Wi)*$n[M]-Y*Yn[M],(X+Wi)*Yn[M]+Y*$n[M]];let K=lo(wi(X-m*P,Y-m*C),us-i.height),re=lo(wi(X+m*P,Y+m*C),us-i.height),ge=bi(Y+m*C,X+m*P)-bi(Y-m*C,X-m*P);T+=30*ge**2+240*(re.p-K.p)**2+120*(re.k-K.k)**2+60*(re.a-K.a)**2}return{body:b,maxStride:hn(0,y/l),hip:v,effort:T/hn(1,i.n),retarget:E}}function Sy(i,e,[t,n]){if(i.length<3)return 0;let r=i.map(h=>e[h]).sort((h,p)=>h[0]-p[0]||h[1]-p[1]),o=[],c=(h,p)=>{for(;o.length>=p+2;){let d=o[o.length-2],m=o[o.length-1];if((m[0]-d[0])*(h[1]-d[1])-(m[1]-d[1])*(h[0]-d[0])>1e-9)break;o.pop()}o.push(h)};for(let h of r)c(h,0);let l=o.length-1;for(let h=r.length-2;h>=0;h--)c(r[h],l);let u=1/0;for(let h=1;h<o.length;h++){let p=o[h-1],d=o[h],m=d[0]-p[0],g=d[1]-p[1];u=qn(u,(m*(n-p[1])-g*(t-p[0]))/hn(1e-8,wi(m,g)))}return u}function by(i,e,t){let{stride:n,active:r,n:o,height:c}=i,l=xy(i,e,t),{body:u,maxStride:h,hip:p,effort:d}=l,m=gd(r,u,us-c),g=Sy(r,u,m),x=u.map(N=>Ei(N,t)),[b,y]=Ei(m,t),v=10,T=0,E=0,M=0,P=0,C=0;for(let N=0;N<o;N++){let G=r[N],[X,Y]=x[G],q=X-b,$=Y-y;if(o===4){let H=r[(N+2)%4],[K,re]=x[H],ge=(K-X)*$-(re-Y)*q,Ne=hn(.01,wi(K-X,re-Y));P=hn(P,qt(ge)/Ne),C+=md(q+K-b,$+re-y)/16,M+=md(qt(q)-2.28,qt($)-1.9)/4,E|=1<<(q>0?1:0)+($>0?2:0)}if(o===3){let[H,K]=x[r[(N+1)%o]];T+=qt(K-Y)/hn(.01,wi(H-X,K-Y))}for(let H=0;H<N;H++){let[K,re]=x[r[H]],ge=qt(Y-re),Ne=qt(X-K);v=qn(v,wi(ge,hn(0,Ne-2*n*i.ext)))}}let O=ls(t+i.course-i.yaw),F=ls(i.yaw+O),R=o===4?1.35:o===3?1.08:1.55,A=hn(0,n-h),B=-.072*qt(O)-.0018*d-.04*l.retarget+.28*qn(.66,p)+.115*qn(h-n,1)-1.4*hn(0,R-g)**2-8*hn(0,.26-g)-12*hn(0,.37-v)**2-10*A-4*hn(0,i.reserve-p)-(o===4?3.4*P**2+.7*C+.3*M+(E===15?0:.4):0)+(o===3?.75*T:0);return{yaw:F,offset:ls(t),turn:O,body:u,travel:x,com:m,margin:g,maxStride:h,clearance:v,lineGap:P,quadrants:o===4&&E===15,effort:d,score:B,template:e.name}}function My(i,e){let{stride:t,active:n,height:r,lift:o,heave:c,ext:l}=i,u=1/0,h=-1;for(let p of n){let[d,m]=e.body[p],g=$n[p]*d+Yn[p]*m-Wi,x=$n[p]*m-Yn[p]*d,b=Un(Ln[p]+e.offset),y=-Mi(Ln[p]+e.offset);for(let v=0;v<=16;v++){let T=t*l*(v/8-1),E=g+b*T,M=x+y*T,P=wi(E,M),C=Da-qt(bi(M,E));for(let O=0;O<=8;O++)C=qn(C,lo(P,us-r-c+(o+2*c)*O/8).gap);C<u&&(u=C,h=p)}}return{minJoint:u,limitingLeg:h}}function mh(i,e={}){let t=gy(i,e),{active:n,n:r,stride:o,course:c,yaw:l,reserve:u}=t;t.supplied=e.body;let h=ls(l-c),p=r===4?[1<<n[0]|1<<n[2],1<<n[1]|1<<n[3]]:[];if(r<3){let E=Ln.map(M=>ph(3.17,M));return{mask:i,yaw:ls(l),course:c,offset:h,turn:0,stride:o,body:E,travel:E.map(M=>Ei(M,h)),world:E.map(M=>Ei(M,l)),pairs:p,score:0,margin:0,lineGap:0,clearance:0,maxStride:0,minJoint:0,effort:0,feasible:!1,com:[0,0],limitingLeg:-1,ranking:[],template:"hold"}}let d=yy(t),m=[];function g(E){let M;for(let P of d){let C=by(t,P,E);(!M||C.score>M.score)&&(M=C)}m.push(M)}if(g(h),!e.fixed){let E=cs(e.steps??24,4,72);for(let M=0;M<E;M++){let P=ls(M*Ur/E-h);qt(P)>Ur/2&&(P-=Math.sign(P)*Ur),qt(P)>1e-7&&g(h+P)}}let x=m[0];m.sort((E,M)=>M.score-E.score);let b=m[0],y=My(t,b),v=m.map(({yaw:E,offset:M,turn:P,score:C,maxStride:O,margin:F,lineGap:R,clearance:A,effort:B,template:N})=>({yaw:E,offset:M,turn:P,score:C,maxStride:O,margin:F,lineGap:R,clearance:A,effort:B,template:N})),T=y.minJoint>=u-1e-6&&b.margin>.06&&b.clearance>.22&&b.maxStride>=o-1e-5;return{...b,...y,mask:i,course:c,stride:o,pairs:p,world:b.body.map(E=>Ei(E,b.yaw)),feasible:T,ranking:v,gain:b.score-x.score}}var{min:Sd,max:Ai,abs:_d,sqrt:Fa,PI:wy}=Math,vd=2*wy,ti=9.81,yd=6,bd=24,un=i=>new Float64Array(i),Ey=[3,7,13,40,40,18],Ty=[.45,.48,.45,1,1,.45];var Ay=[0,0,1],Md=(i,e)=>{if(!Number.isFinite(i))throw new Error("MPC requires finite "+e);return i};function fs(i,e){if(!i||i.length!==6)throw new Error("MPC expects six "+e);for(let t=0;t<6;t++)Md(i[t],e)}function Ti(i,e){if(!(i>=0&&Number.isFinite(i)))throw new Error("MPC requires nonnegative finite "+e);return i}function Cy({p:i,v:e,mass:t,inertia:n,targets:r,contacts:o,h:c=.06,mu:l=.78,cap:u=3200,effort:h=.005,wp:p=Ey,wv:d=Ty,terminal:m=1.5}){let g=r?.length;if(!g||g!==o?.length)throw new Error("MPC requires one target per contact interval");if(!Number.isInteger(g)||g>512)throw new Error("Invalid horizon");if(!(t>0&&c>0&&Number.isFinite(t+c)))throw new Error("Invalid mass or step");if(!n||n.length!==3||!n.every(re=>re>0&&Number.isFinite(re)))throw new Error("Expected three positive world inertias in kg m^2");fs(i,"initial positions"),fs(e,"initial velocities"),fs(p,"position weights"),fs(d,"velocity weights"),Ti(m,"terminal weight"),Ti(h,"effort"),Ti(u,"force cap"),Ti(l,"friction");for(let re=0;re<6;re++)Ti(p[re],"position weight"),Ti(d[re],"velocity weight");let x=t*ti,b=c*c,y=.5*b,v=x/n[0],T=x/n[1],E=x/n[2],M=un(12*(g+1)),P=un(M.length),C=un(12),O=new Int32Array(8*g),F=new Int32Array(g+1),R=new Uint8Array(g),A=un(bd*g),B=un(A.length),N=un(8*g),G=un(N.length),X=un(N.length),Y=un(N.length),q=un(3),$=un(6);P.set(i,0),P.set(e,6),M.set(i,0),M.set(e,6);let H=0,K=0;for(let re=0;re<g;re++){let ge=(re+1)*12,Ne=r[re];fs(Ne.p,"positions"),fs(Ne.v,"velocities"),M.set(Ne.p,ge),M.set(Ne.v,ge+6),M[ge+5]-=vd*Math.round((M[ge+5]-M[ge-7])/vd);for(let ce=0;ce<3;ce++)q[ce]=.5*(M[ge-12+ce]+M[ge+ce]);let qe=g-re,ot=b*b*(qe*(4*qe*qe-1)/12+(m-1)*(qe-.5)**2),et=b*(qe+m-1);for(let ce=0;ce<6;ce++)$[ce]=ot*p[ce]+et*d[ce];let he=ti*ti*($[0]+$[1]+$[2]);for(let ce=0;ce<8;ce++){let be=o[re][ce];if(!be)continue;let De=be.p??be,Ce=be.normal??Ay,me=8*re+ce,Pe=3*me,W=Ti(be.fraction??1,"contact fraction");if(W>1)throw new Error("Contact fraction exceeds one");if(N[me]=Ti(be.cap??u,"force cap")*W/x,!N[me])continue;G[me]=Ti(be.mu??l,"friction"),X[me]=h*Ti(be.cost??1,"load penalty");let at=Fa(Ce[0]**2+Ce[1]**2+Ce[2]**2);if(!(at>0&&Number.isFinite(at)))throw new Error("Bad contact normal");for(let Be=0;Be<3;Be++)B[Pe+Be]=Ce[Be]/at,A[Pe+Be]=Md(De[Be]-q[Be],"contact position");let Ge=A[Pe]**2,je=A[Pe+1]**2,ze=A[Pe+2]**2,At=v*v*$[3]*(je+ze)+T*T*$[4]*(Ge+ze)+E*E*$[5]*(Ge+je);Y[me]=Ai(1e-8,X[me]+(he+At)/3),O[H++]=me,R[re]|=1<<ce}F[re+1]=H,R[re]&&K++}return{N:g,h:c,h2:b,hh:y,mg:x,sx:v,sy:T,sz:E,target:M,state:P,lambda:C,active:O,edge:F,mask:R,r:A,normal:B,C:N,Mu:G,e:X,D:Y,total:H,stanceSteps:K,wp:p,wv:d,terminal:m}}function gh(i,e,t){let{N:n,h:r,hh:o,sx:c,sy:l,sz:u,state:h,target:p,lambda:d,active:m,edge:g,r:x,e:b,wp:y,wv:v,terminal:T}=i,E=0;for(let M=0;M<n;M++){let P=0,C=0,O=-1,F=0,R=0,A=0;for(let X=g[M];X<g[M+1];X++){let Y=m[X],q=3*Y,$=e[q],H=e[q+1],K=e[q+2],re=x[q],ge=x[q+1],Ne=x[q+2];P+=$,C+=H,O+=K,F+=ge*K-Ne*H,R+=Ne*$-re*K,A+=re*H-ge*$,E+=b[Y]*($*$+H*H+K*K)}let B=M*12,N=B+12,G=M+1===n?T:1;d[0]=ti*P,d[1]=ti*C,d[2]=ti*O,d[3]=c*F,d[4]=l*R,d[5]=u*A;for(let X=0;X<yd;X++){let Y=B+X,q=N+X,$=d[X];h[q]=h[Y]+r*h[Y+6]+o*$,h[q+6]=h[Y+6]+r*$;let H=h[q]-p[q],K=h[q+6]-p[q+6];E+=G*(y[X]*H*H+v[X]*K*K)}}if(!t)return .5*E;t.fill(0),d.fill(0);for(let M=n-1;M>=0;M--){let P=12*(M+1),C=M+1===n?T:1;for(let G=0;G<yd;G++){let X=P+G;d[G]+=C*y[G]*(h[X]-p[X]),d[G+6]+=C*v[G]*(h[X+6]-p[X+6])}let O=ti*(o*d[0]+r*d[6]),F=ti*(o*d[1]+r*d[7]),R=ti*(o*d[2]+r*d[8]),A=c*(o*d[3]+r*d[9]),B=l*(o*d[4]+r*d[10]),N=u*(o*d[5]+r*d[11]);for(let G=g[M];G<g[M+1];G++){let X=m[G],Y=3*X,q=x[Y],$=x[Y+1],H=x[Y+2],K=b[X];t[Y]=O+B*H-N*$+K*e[Y],t[Y+1]=F+N*q-A*H+K*e[Y+1],t[Y+2]=R+A*$-B*q+K*e[Y+2]}for(let G=0;G<6;G++)d[G+6]+=r*d[G]}return .5*E}function _h(i,e,t,n,r,o,c,l){let u=o[e],h=o[e+1],p=o[e+2],d=t*u+n*h+r*p,m=t-d*u,g=n-d*h,x=r-d*p,b=Fa(m*m+g*g+x*x),y=Sd(l,Ai(0,b<=c*d?d:(d+c*b)/(1+c*c))),v=b>c*y?c*y/b:1;i[e]=u*y+m*v,i[e+1]=h*y+g*v,i[e+2]=p*y+x*v}function xd(i,e,t,n,r){let{active:o,total:c,D:l,normal:u,Mu:h,C:p}=i;for(let d=0;d<c;d++){let m=o[d],g=m*3,x=1/(r*l[m]);_h(n,g,e[g]-x*t[g],e[g+1]-x*t[g+1],e[g+2]-x*t[g+2],u,h[m],p[m])}}function Ry(i,e){let{N:t,h:n,mg:r,normal:o,Mu:c,C:l,active:u,total:h,edge:p,stanceSteps:d,target:m}=i,g=un(i.r.length),x=e&&e.length===g.length?e:null,b=1/(Ai(d,1)*ti*n),y=(m[12*t+6]-m[6])*b,v=(m[12*t+7]-m[7])*b,T=(m[12*t+8]-m[8]+t*n*ti)*b;for(let E=0;E<t;E++)for(let M=p[E];M<p[E+1];M++){let P=u[M],C=3*P,O=1/(p[E+1]-p[E]);x&&Number.isFinite(x[C]+x[C+1]+x[C+2])&&(x[C]||x[C+1]||x[C+2])?_h(g,C,x[C]/r,x[C+1]/r,x[C+2]/r,o,c[P],l[P]):_h(g,C,O*y,O*v,O*T,o,c[P],l[P])}return g}function Py(i,e,t){let{normal:n,Mu:r,C:o,active:c,total:l}=i,u=0;for(let h=0;h<l;h++){let p=c[h],d=3*p,m=t[d],g=t[d+1],x=t[d+2],b=n[d],y=n[d+1],v=n[d+2],T=b*m+y*g+v*x,E=Fa((m-T*b)**2+(g-T*y)**2+(x-T*v)**2);u+=m*e[d]+g*e[d+1]+x*e[d+2]-o[p]*Sd(0,T-r[p]*E)}return Ai(0,u)}function wd(i){let e=Cy(i),{N:t,total:n,active:r,D:o}=e,c=t*bd,l=i.iterations??24;if(!Number.isInteger(l)||l<0||l>5e4)throw new Error("Invalid iteration count");let u=Ry(e,i.warm),h=un(c),p=un(c),d=un(c),m=u.slice(),g=un(c),x=gh(e,u,h),b=Ai(1,n*.9),y=1,v=1,T=0;g.set(h);for(let C=0;n&&C<l;C++){let O=1/0,F=0;for(let G=0;G<14;G++){xd(e,m,g,p,b),O=gh(e,p,d),v++;let X=0,Y=0;F=0;for(let q=0;q<n;q++){let $=r[q],H=$*3,K=o[$];for(let re=H;re<H+3;re++){let ge=p[re]-m[re];Y+=K*ge*ge,X+=ge*(d[re]-g[re]),F=Ai(F,_d(p[re]-u[re]))}}if(X>b*Y+1e-21)b=Ai(b*1.05,1.1*X/Y);else if(O>x+1e-12&&y!==1)y=1,m.set(u),g.set(h);else break}if(!(O<=x+1e-11))break;T++;let R=.5*(1+Fa(1+4*y*y)),A=(y-1)/R;for(let G=0;G<c;G++)m[G]=p[G]+A*(p[G]-u[G]),g[G]=d[G]+A*(d[G]-h[G]);let B=u;u=p,p=B;let N=h;if(h=d,d=N,x=O,y=R,b=Ai(.05,.88*b),F<1e-11)break}x=gh(e,u,h),v++,xd(e,u,h,p,b);let E=Py(e,u,h)/t,M=0;for(let C=0;C<c;C++)M=Ai(M,_d(p[C]-u[C])),u[C]*=e.mg;let P=x/t;if(!Number.isFinite(P+M+E))throw new Error("Non-finite contact solution");return{forces:u,score:P,res:M,gap:E,lower:Ai(0,P-E),iterations:T,calls:v,gate:e.mask,h:e.h,state:e.state}}var{min:Ed,max:Iy}=Math,Dy=i=>i-Math.floor(i);function Fy(i,e,t,n){if(!e.length)return;let r=9.81,o=i.d.subtree_com,c=i.ax/r,l=i.ay/r,u=e.reduce((x,b)=>x+i.fit[b][2],0)/e.length,h=o[5]-u,p=o[3]-h*c,d=o[4]-h*l,m=e.slice(),g;for(;;){let x=m.length,b=0,y=0;for(let F of m)b+=i.fit[F][0]/x,y+=i.fit[F][1]/x;let v=.01,T=.01,E=0;for(let F of m){let R=i.fit[F][0]-b,A=i.fit[F][1]-y;v+=R*R,E+=R*A,T+=A*A}let M=v*T-E*E,P=((p-b)*T-(d-y)*E)/M,C=((d-y)*v-(p-b)*E)/M;g=m.map(F=>1/x+P*(i.fit[F][0]-b)+C*(i.fit[F][1]-y));let O=Ed(...g);if(O>=0||x===1)break;m.splice(g.indexOf(O),1)}m.forEach((x,b)=>{let y=Ed(3200,Iy(0,g[b])*i.mass*r),v=n+3*x;t[v]=y*c,t[v+1]=y*l,t[v+2]=y})}function Td(i){let e=performance.now(),t=i.p,n=t.T/12,r=new Uint8Array(12),o=new Float64Array(288);for(let c=0;c<12;c++){let l=[];for(let u of i.active){let h=i.air[u],p=h?h.start+h.dur-i.t:0,d=i.moving?Dy(t.phase[u]+t.duty-i.phase)*t.T:1/0;i.moving&&!h&&d>t.T-.00201&&(d=0),h&&d<p&&(d+=t.T);let m=c*n;m+1e-8<p||m>=d&&m<d+t.T*(1-t.duty)||(r[c]|=1<<u,l.push(u))}Fy(i,l,o,24*c)}i.plan={classic:!0,p:t,gate:r,forces:o,h:n,lead:0,score:0,iterations:0},i.lastMS=performance.now()-e,i.next=i.tick+20,i.reselect=!1,i.solved++}var{sin:sn,cos:fn,atan2:bh,asin:Ad,hypot:ds,min:_n,max:Nn,abs:ni,PI:Cd,sqrt:Ww}=Math,Ly=2*Cd,vh=i=>i*i*i*(10+i*(-15+6*i)),yh=i=>i-Math.floor(i),on=i=>bh(sn(i),fn(i)),ps=[[-.95,.95],[-.6,2.05],[-2.95,-.11],[-2.8,.75]],Uy=[12e4,21e4,167e3,1e5],Ny=[6e3,14500,10300,5200],xh=i=>bh(2*(i[3]*i[6]+i[4]*i[5]),1-2*(i[5]*i[5]+i[6]*i[6])),Sh=i=>new Float64Array(i),ho=(i,e,t)=>[i*fn(t)-e*sn(t),i*sn(t)+e*fn(t)],La=(i,e,t)=>i+gt(e-i,-t,t),Oy=()=>0;function ms(i,e){let t=wn(i).length,n=e.mode||"run",r=e.speed??2.4,[o,c,l,u]=ch(n,t,r),h=e.course??0,p=e.assist&&e.auto!==!1&&i===189&&!Aa(n),d=e.yaw??0,m=p?d+.5*on(2*(h-d)):d,g={mode:n,speed:r,course:h,yaw:m,fixed:e.auto===!1||p,period:e.T??o,duty:e.duty??c,lift:e.lift??l,height:or,heave:e.amp??u},x=mh(i,g);if(n==="strider"&&e.compact&&t===3){let b=x.body.map(([v,T])=>[v*.865,T*.865]),y=mh(i,{...g,body:b,fixed:!0,yaw:x.yaw});y.feasible&&(x={...y,body:b,template:"compact tripod"},x.world=b.map(v=>Ei(v,x.yaw)),x.travel=b.map(v=>Ei(v,x.yaw-h)))}return e.basic&&(x.body=En.map(b=>[(e.radius||3.17)*fn(b),(e.radius||3.17)*sn(b)]),x.world=x.body.map(b=>Ei(b,x.yaw)),x.travel=x.body.map(b=>Ei(b,x.yaw-h))),x}var Ua=class extends wa{constructor(e,t={}){let n={mode:"run",mask:255,speed:2.4,auto:!0,yaw:0,course:0,...t},r=ms(n.mask,n);super(e,n.mask,r.body,{...n,course:void 0,yaw:r.yaw}),this.opts=n,this.pose=r,this.course=n.course,this.ground=n.world?.height||Oy,this.mode=n.mode,this.target=n.speed,this.tick=0,this.phase=0,this.cycles=0,this.ang=this.heading=r.yaw,this.rotSpeed=0,this.X=this.q[0],this.Y=this.q[1],this.vx=this.vy=this.ax=this.ay=0,this.zbase=this.q[2],this.zvel=0,this.dest=r.world.map(([o,c])=>[o+this.X,c+this.Y,this.ground(o+this.X,c+this.Y)+It]),this.air=Array(8).fill(null),this.ref=this.q.slice(7),this.rate=Sh(32),this.buf2=new e.DoubleBuffer(this.m.nv),this.acc=Sh(this.m.nv),this.totalClipped=this.totalOff=this.flights=this.offTicks=this.guards=this.solved=this.iterations=0,this.prevContact=!!this.contacts,this.jmin=1/0,this.breach=0,this.posWork=this.negWork=this.u2=0,this.lastMS=0,this.plan=null,this.afterDrop=0,this.guard=!1,this.load=0,this.setup()}destroy(){this.buf2.delete(),super.destroy()}get actualYaw(){return xh(this.q)}get tilt(){return 2*Ad(_n(1,ds(this.q[4],this.q[5])))}setup(){let e=this.opts;this.choices=nd(this.mask,this.pose,this.mode,this.target,e),this.p=this.choices[e.index||0]||this.choices[0],this.next=0,this.reselect=!0,this.plan=null,this.heading=this.ang+on(this.pose.yaw-this.ang),this.cap=e.guard===!1?6:_n(6,.94*(this.pose.maxStride||2.1)/(this.p.T*this.p.duty)),Ta(this.mode)&&(this.cap=_n(this.cap,ah(this.mode))),Aa(this.mode)&&(this.cap=_n(this.cap,this.active.length===8?ah(this.mode):.35)),this.active.length<3&&(this.cap=0)}command(e={}){Object.assign(this.opts,e),this.mode=this.opts.mode,this.target=this.opts.speed,this.course=this.opts.course,this.pose=ms(this.mask,{...this.opts,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()}release(e){let t=e&this.mask;if(t===this.mask)return;this.build(t),this.buf2.delete(),this.buf2=new this.M.DoubleBuffer(this.m.nv),this.acc=Sh(this.m.nv);for(let r=0;r<8;r++)t>>r&1||(this.air[r]=null);this.u.fill(0),this.afterDrop=this.tick,this.prevContact=!!this.contacts,this.offTicks=0;let n={};this.opts.recover&&(this.active.length===3&&(n.mode="bound"),this.active.length===4&&(n.mode="trot")),this.command(n)}detach(e){this.release(this.mask&~(1<<e))}bounce(e,t){let n=e.amp*vh(_n(1,ds(this.vx,this.vy)/2.4)),r=Ly*e.freq,o=r*(t-e.mid);return[-n*fn(o),n*r/e.T*sn(o)]}legAnchor(e,t,n=0){if(this.crossing){let d=this.crossing.anchor(this,e);if(d)return d;let m=this.dest[e].slice();return m.unsafe=!0,m}let r=this.ang+t*this.rotSpeed,o=this.pose.body[e],c=ho(o[0],o[1],r),l=gt(this.target*fn(this.course)-this.vx,-ni(this.ax)*t,ni(this.ax)*t),u=gt(this.target*sn(this.course)-this.vy,-ni(this.ay)*t,ni(this.ay)*t),h=this.X+c[0]+t*(this.vx+.5*l)+fn(this.course)*n,p=this.Y+c[1]+t*(this.vy+.5*u)+sn(this.course)*n;if(this.survey){let d=this.q[0]-this.X,m=this.q[1]-this.Y,[g,x,b,y]=this.survey.foot(h+d,p+m),v=[g-d,x-m,b+It];return y===!1&&(v.unsafe=!0),v}return[h,p,this.floor(h,p)+It]}floor(e,t){return this.ground(e+this.q[0]-this.X,t+this.q[1]-this.Y)}solveFor(e,t=0,n=20){let{q:r,v:o,ang:c,phase:l,X:u,Y:h,vx:p,vy:d,ax:m,ay:g,rotSpeed:x}=this,b=e.T/12,y=[],v=[],T=this.moving,E=c+on(xh(r)-c),M=bh(2*(r[3]*r[4]+r[5]*r[6]),1-2*(r[4]**2+r[5]**2)),P=Ad(gt(2*(r[3]*r[5]-r[6]*r[4]),-1,1)),C=ho(o[3],o[4],E),O=[u,h,r[2],...ho(M,P,E),E],F=[o[0],o[1],o[2],...C,o[5]],R=new Uint8Array(12),A=Array(8);for(let q of this.active){let $=this.air[q],H=$?Nn(0,$.start+$.dur-this.t):0,K=T?yh(e.phase[q]+e.duty-l)*e.T:1/0;$&&K<H&&(K+=e.T),!$&&K>=e.T-Tt-1e-5&&T&&(K=0);let re=K+e.T*(1-e.duty);A[q]={land:H,lift:K,at:re,now:$?$.end:this.dest[q],next:T?this.legAnchor(q,re+e.T*.5*e.duty,t):this.dest[q]}}for(let q=0;q<12;q++){let $=Array(8).fill(null),H=q*b,K=H+b;for(let Ne of this.active){let{land:qe,lift:ot,at:et,now:he,next:ce}=A[Ne];if(!q&&(qe>1e-8||ot===0))continue;let be=Nn(0,_n(ot,K)-Nn(H,qe)),De=Nn(0,K-Nn(H,et)),Ce=_n(1,(be+De)/b);if(Ce<1e-6)continue;let me=be?he:ce,Pe=ds(me[0]-u-H*p,me[1]-h-H*d);if($[Ne]={p:me,cap:_n(3200,9400/Nn(2,Pe-.32)),fraction:Ce},this.world.asset&&!this.crossing){let[W,at]=me,Ge=gt(5*(this.floor(W+.1,at)-this.floor(W-.1,at)),-.5,.5),je=gt(5*(this.floor(W,at+.1)-this.floor(W,at-.1)),-.5,.5);$[Ne].normal=[-Ge,-je,1]}R[q]|=1<<Ne}let[re,ge]=this.bounce(e,l+K/e.T);y.push($),v.push({p:[u+K*p+.5*K*K*m,h+K*d+.5*K*K*g,this.zbase+re+this.zvel*K,0,0,c+K*x],v:[p+K*m,d+K*g,ge+this.zvel,0,0,x]})}let B=[12,12,20],N=this.d,G=this.m;for(let q=2;q<2+3*this.active.length;q++){let $=N.xipos[3*q]-r[0],H=N.xipos[3*q+1]-r[1],K=N.xipos[3*q+2]-r[2],re=G.body_mass[q];B[0]+=re*(H*H+K*K+.24),B[1]+=re*($*$+K*K+.24),B[2]+=re*($*$+H*H+.24)}let X=wd({h:b,mass:this.mass,inertia:B,mu:.78,p:O,v:F,contacts:y,targets:v,iterations:n});this.iterations++;let Y=A.reduce((q,$)=>q+($?.next?.unsafe?1:0),0);return{...X,h:b,gate:R,lead:t,p:e,misses:Y}}optimize(e){if(Ta(this.mode)&&this.opts.classicMPC!==!0)return Td(this);let t=performance.now(),n=null,r=1/0,o=this.reselect&&this.moving&&this.opts.index==null?this.choices:[this.p],c=gt(.045*((this.v[0]-this.vx)*fn(this.course)+(this.v[1]-this.vy)*sn(this.course)),-.075,.075);for(let l of o)for(let u of e&&!this.crossing&&this.opts.probe!==!1?[0,-.1,.1]:[0]){let h=this.solveFor(l,c+u,this.opts.iterations||24),p=1e4*h.misses+h.score+l.penalty+u*u*.2+(l!==this.p&&this.cycles?.18:0);p<r&&(n=h,r=p)}if(!n)throw Error("No finite force solution");this.plan=n,this.p=n.p,this.next=this.tick+20,this.solved++,this.lastMS=performance.now()-t,this.moving&&(this.reselect=!1)}path(){let e=this.opts,t=this.active.length,n=this.t>=.26&&t>=3,r=on(this.heading-this.ang),o=!this.crossing&&this.clearance?.cap===0,c=!o&&ni(r)>.005&&t>=3,l=n?_n(this.cap,this.target)*(c?gt(1-.65*ni(r),.25,1):1):0,u=e.accel??2.12,h=l*fn(this.course)-this.vx,p=l*sn(this.course)-this.vy,d=_n(6,u/Nn(1e-4,ds(h,p)));this.ax=La(this.ax,h*d,20*Tt),this.ay=La(this.ay,p*d,20*Tt),this.vx+=this.ax*Tt,this.vy+=this.ay*Tt,this.rotSpeed=n&&!o&&this.crossing?.speed!==0?La(this.rotSpeed,gt(1.6*r,-.39,.39),Tt*1.35):0,this.ang+=this.rotSpeed*Tt,this.X+=this.vx*Tt,this.Y+=this.vy*Tt,this.moving=n&&(c||l>.01||ds(this.vx,this.vy)>.03),this.crossing&&!this.crossing.speed&&(this.moving=!1);let m=this.q[0],g=this.q[1],x=0;if(this.crossing)for(let b of this.active){let y=this.air[b],v=y?y.from[2]+(y.end[2]-y.from[2])*vh(gt((this.t-y.start)/y.dur,0,1)):this.dest[b][2];x+=(v-It)/t}else{x=this.ground(m,g)*.42;for(let b of this.active){let y=ho(...this.pose.body[b],this.ang);x+=.58*this.ground(m+y[0],g+y[1])/t}}this.zvel=La(this.zvel,gt((or+x-this.zbase)*8,-.85,.85),Tt*6),this.zbase+=this.zvel*Tt,this.moving&&(this.phase+=Tt/this.p.T,this.phase>=1&&(this.phase--,this.cycles++,this.reselect=!0))}control(){if(this.symmetric&&this.turning&&this.clocking&&ni(on(this.actualYaw-this.ang))>.08&&this.tick-(this.rebase||0)>60){this.rebase=this.tick;let R=on(this.actualYaw-this.ang),A=fn(R),B=sn(R),N=G=>{let X=G[0]-this.X,Y=G[1]-this.Y;G[0]=this.X+A*X-B*Y,G[1]=this.Y+B*X+A*Y};this.ang+=R;for(let G of this.active)N(this.dest[G]),this.air[G]&&(N(this.air[G].from),N(this.air[G].end))}this.path();let e=!1;for(let R of this.active){let A=this.air[R],B=this.p,N=yh(this.phase-B.phase[R]);(A?this.t>=A.start+A.dur:this.moving&&N>=B.duty&&N<B.duty+Tt/B.T)&&(e=!0)}(this.tick>=this.next||e)&&this.optimize(e);let{p:t,phase:n,X:r,Y:o,vx:c,vy:l,ang:u,ref:h,rate:p,active:d,acc:m,v:g,q:x}=this,[b]=this.bounce(t,n),y=this.symmetric&&!this.turning?5:1,v=on(xh(x)-u),T=gt(-1.9*y*v-.14*(g[5]-this.rotSpeed),-Nn(.49,y*.22),Nn(.49,y*.22)),E=-(g[0]-c)*sn(this.course)+(g[1]-l)*fn(this.course),M=gt(-.6*E,-1.1,1.1)*(this.mode==="bound"&&this.symmetric&&this.turning?.25:1);this.clip=0,this.guard=!1;for(let R=0;R<d.length;R++){let A=d[R],B=this.dest[A],N=yh(n-t.phase[A]),G=A*4;if(!this.air[A]&&this.moving&&N>=t.duty&&N<t.duty+Tt/t.T+1e-6){let $=t.T*(1-t.duty),H=this.legAnchor(A,$+.5*t.T*t.duty,this.plan.lead),K=ds(H[0]-B[0],H[1]-B[1]),re=_n(1,5.8/Nn(.01,K));re<1&&(H[0]=B[0]+re*(H[0]-B[0]),H[1]=B[1]+re*(H[1]-B[1]));let ge=0;for(let ot=1;ot<7;ot++){let et=ot/7;ge=Nn(ge,this.floor((1-et)*B[0]+et*H[0],(1-et)*B[1]+et*H[1])+It-((1-et)*B[2]+et*H[2]))}let Ne={start:this.t,dur:$,from:B.slice(),end:H,peak:H.peak,lift:t.lift+_n(.4,ge*1.3)},qe=!H.unsafe&&!this.crossing&&this.clearance?.flight(this,A,Ne);qe&&(this.clearance.rejected=qe),H.unsafe||qe?(this.holdUntil=this.tick+160,this.rejected=(this.rejected||0)+1):this.air[A]=Ne}let X=this.air[A];if(X){let $=_n(1,(this.t-X.start)/X.dur),H=vh($);if(X.peak!==void 0)oo(X,$,B);else{for(let K=0;K<3;K++)B[K]=X.from[K]+(X.end[K]-X.from[K])*H;B[2]+=X.lift*sn(Cd*$)**2}$>=1&&(this.air[A]=null)}else B[0]+=Tt*(T*(B[1]-o)+M*sn(this.course)),B[1]-=Tt*(T*(B[0]-r)+M*fn(this.course));let Y=ho(B[0]-r,B[1]-o,-u),q=h.slice(G,G+4);Lr(A,...Y,B[2]-this.zbase-b,h,G);for(let $=0;$<4;$++){let H=G+$,K=ps[$][0]+.045,re=ps[$][1]-.045;(h[H]<K||h[H]>re)&&(this.guard=!0,this.guards++),h[H]=gt(h[H],K,re);let ge=(h[H]-q[$])/Tt;m[6+4*R+$]=gt((ge-p[H])/Tt,-130,130),p[H]=ge}}m[0]=this.ax,m[1]=this.ay,d.length&&this.M.mj_mulM(this.m,this.d,this.buf2,m);let P=this.buf2.GetView(),C=this.d.ctrl,O=this.d.qfrc_bias,F=this.plan.forces;for(let R=0;R<d.length;R++){let A=d[R],B=4*A,N=3*A,G=h[B]+En[A]+u,X=h[B+1],Y=X+h[B+2],q=Y+h[B+3],$=fn(G),H=sn(G),K=Qn*fn(q),re=K+yi*fn(Y),ge=re+zi*fn(X),Ne=Qn*sn(q),qe=Ne+yi*sn(Y),ot=qe+zi*sn(X),et=$*F[N]+H*F[N+1],he=$*F[N+1]-H*F[N],ce=F[N+2],be=[ge*he,ge*ce-ot*et,re*ce-qe*et,K*ce-Ne*et];for(let De=0;De<4;De++){let Ce=B+De,me=R*4+De,Pe=O[6+me]+(this.opts.ff??.93)*P[6+me]+30*p[Ce]-(this.air[A]?0:this.opts.force??1)*be[De]+Uy[De]*(this.opts.kp??(this.plan.classic?.55:1))*(h[Ce]-x[7+Ce])+Ny[De]*(this.opts.kd??(this.plan.classic?.72:1))*(p[Ce]-g[6+Ce]),W=g[6+Ce],at=W<0?x[7+Ce]-ps[De][0]:ps[De][1]-x[7+Ce];if(at<.035+.009*ni(W)&&ni(W)>.25){let Ge=gt((.035+.009*ni(W)-at)/.032,0,1);Pe=(1-Ge)*Pe-Ge*Math.sign(W)*xi[De],this.guards++}this.u[Ce]=C[me]=gt(Pe,-xi[De],xi[De]),ni(this.u[Ce])>=xi[De]-1e-5&&this.clip++}}}step(){this.control(),this.physics(),this.tick++,this.clip&&this.totalClipped++;for(let e of this.active)for(let t=0;t<4;t++){let n=e*4+t,r=this.q[n+7],o=_n(r-ps[t][0],ps[t][1]-r);this.jmin=_n(this.jmin,o),o<0&&this.breach++;let c=this.u[n]*this.v[n+6]*Tt;this.posWork+=Nn(0,c),this.negWork+=Nn(0,-c),this.u2+=Tt*(this.u[n]/xi[t])**2}this.contacts?(this.prevContact&&this.offTicks>10&&!this.fault&&this.flights++,this.offTicks=0,this.prevContact=!0):(this.offTicks++,this.totalOff++)}};var Na=class extends Ua{control(){if(super.control(),!(!this.loose||this.active.length!==4||this.opts.brakeGuard===!1)){this.clip=0;for(let e=0;e<this.active.length;e++)for(let t=0;t<4;t++){let n=4*this.active[e]+t,r=this.q[7+n],o=this.v[6+n],c=o<0?r-ro[t][0]:ro[t][1]-r,l=1.5*(o*o*.5/[34,30,32,33][t]+Math.abs(o)*.004)+.025;if(c<l&&Math.abs(o)>.08){let u=gt((l-c)/.055,0,1);this.u[n]=this.d.ctrl[4*e+t]=(1-u)*this.u[n]-u*Math.sign(o)*xi[t],this.guards++}Math.abs(this.u[n])>=xi[t]-1e-5&&this.clip++}}}command(e={}){this.capture=null,super.command(e)}release(e){let t=this.mask;if(super.release(e),t===this.mask||this.active.length!==4||this.mode!=="trot"||!this.opts.recover||this.opts.catchStep===!1||this.mask>>4===(this.mask&15))return;let n=r=>this.active.reduce((o,c)=>{let l=this.air[c],u=l&&l.start+l.dur-this.t>.16,h=this.dest[c],p=h[0]-this.X,d=h[1]-this.Y,m=this.pose.body[c],g=Math.cos(this.ang),x=Math.sin(this.ang),b=(g*m[0]-x*m[1]-p)*this.vx+(x*m[0]+g*m[1]-d)*this.vy+(u?2:0);return o+(r.phase[c]===0?b:0)},0);this.capture={start:this.tick,heading:this.heading,choices:this.choices},this.choices=[...this.choices].sort((r,o)=>n(o)-n(r)).slice(0,1),this.p=this.choices[0],this.phase=.28,this.heading=this.ang;for(let r of this.active){let o=this.air[r],c=this.dest[r];if(!o||o.start+o.dur-this.t<.09)continue;let l=this.floor(c[0],c[1])+It,u=Math.max(.14,Math.sqrt(Math.max(0,c[2]-l))*.33),h=c[0]+.18*this.vx,p=c[1]+.18*this.vy;this.air[r]={start:this.t,dur:u,lift:0,from:c.slice(),end:[h,p,this.floor(h,p)+It]}}}path(){let e=this.capture;if(e){let t=(this.tick-e.start)*.002;t>.7&&(this.choices=e.choices),t>=1.5&&(this.heading=e.heading,this.capture=null)}super.path()}};var{sin:ky,cos:By,abs:Oa,min:Ci,hypot:zy,PI:Rd}=Math;function Mh(i){return wn(i).length!==3?null:En.find((e,t)=>i>>t&1&&i>>(t+3)%8&1&&i>>(t+5)%8&1)??null}function Pd(i,e){if(!e.assist||e.auto===!1||!["bound","strider"].includes(e.mode))return null;let t=Mh(i);return t===null?null:on((e.course??0)-t)}function Vy(i,e){return e.assist&&e.speed>2.4&&wn(i).length===4&&ms(i,e).minJoint<.12}var Id=class extends Na{constructor(e,t={}){let n=t.mask??255,r=Pd(n,t),o=Vy(n,t);super(e,r!==null?{...t,yaw:r,auto:!1}:o?{...t,speed:2.4}:t),r!==null&&(this.opts.auto=!0,this.opts.yaw=t.yaw??0),o&&(this.opts.speed=this.target=t.speed),this.stage="Ready",this.limitSpeed=Ci(this.cap,this.target),this.aimYaw=this.heading,this.ramp=this.limitSpeed,this.changeTick=-1e4,this.aligned=this.driftTime=0,this.tripod(r)}tripod(e){if(this.mode==="strider"){this.symmetric=e!==null,this.clocking=!1,this.primary=this.p,this.cap=Ci(this.cap,1.5);return}this.symmetric=e!==null,this.clocking=!1,this.primary=null,this.symmetric&&(this.p={...this.p,T:.48,duty:.56,mid:.28,freq:1,amp:.08,lift:.14,name:"Axial bound",phase:Array(8).fill(0)},this.choices=[this.p],this.primary=this.p)}command(e={}){let t=this.aimYaw,n=this.mode;super.command(e);let r=Pd(this.mask,this.opts);if(this.opts.assist&&this.active.length===4&&this.pose.minJoint<.12&&this.target>2.4?(this.pose=ms(this.mask,{...this.opts,speed:2.4,yaw:this.opts.auto?this.actualYaw:this.opts.yaw}),this.setup()):r!==null&&(this.pose=ms(this.mask,{...this.opts,auto:!1,yaw:r}),this.setup()),this.tripod(r),this.aimYaw=this.heading,!this.opts.assist)return;if(this.mode==="strider"&&this.symmetric&&e.speed===0){this.turning=!1;return}(this.tick>0&&n==="bound"&&this.mode==="strider"&&this.symmetric||Oa(on(t-this.heading))>.1||Oa(on(this.actualYaw-this.heading))>.14)&&this.startTurn()}startTurn(){this.changeTick=this.tick,this.aligned=this.driftTime=0,this.turning=!0}release(e){let t=this.mask;super.release(e),!(t===this.mask||!this.opts.assist)&&(this.active.length>=5&&this.opts.recover&&["stride","gallop"].includes(this.mode)&&this.command({mode:"run"}),this.startTurn())}bounce(e,t){if(!this.symmetric||e!==this.primary||!this.moving)return super.bounce(e,t);let n=2*Rd*(t-e.mid);return[-e.amp*By(n),e.amp*2*Rd/e.T*ky(n)]}switchClock(e){this.choices=[this.p=e],this.phase=0,this.next=0}pivot(){let e=Array(8).fill(0),t=this.active.indexOf(En.indexOf(Mh(this.mask))),n=on(this.aimYaw-this.actualYaw)>0?1:2;this.active.forEach((r,o)=>e[r]=(o+3-t)*n%3/3),this.switchClock({...this.primary,T:.48,duty:.67,amp:0,lift:.075,phase:e,name:"Pivot steps"}),this.clocking=!0}optimize(e){super.optimize(this.mode==="strider"?!1:e)}control(){let e=this.target,t=this.course,n=this.symmetric&&this.mode==="strider"&&!this.turning;if(n&&e<=.01)this.heading=this.ang;else if(n){let r=gt(on(t-this.opts.course),-.95,.95);this.heading=this.ang+gt(on(this.aimYaw+r-.14-this.ang),-.18/1.6,.18/1.6),this.course=this.ang+Mh(this.mask)}this.symmetric&&this.turning&&(this.target=Ci(this.target,this.mode==="strider"?.2:.28)),super.control(),this.target=e,this.course=t}path(){if(!this.opts.assist||this.active.length<3){this.stage=this.active.length<3?"Brake":"Trial",this.limitSpeed=Ci(this.cap,this.target),super.path();return}let e=this.symmetric&&this.mode==="strider"&&!this.turning?this.heading:this.aimYaw,t=this.active.length,n=Oa(on(e-this.actualYaw)),r=zy(this.vx,this.vy),o=this.cap;if(this.symmetric&&!this.turning&&(this.mode!=="strider"||this.target>.01)){this.driftTime=n>.15?this.driftTime+Tt:0;let p=this.mode==="strider"&&this.opts.compact&&this.opts.speed>.75*this.cap;this.driftTime>(p?.4:.32)&&this.startTurn()}let c=(this.tick-this.changeTick)*Tt,l=this.capture?1.5:t===3?.4:.18,u=Ci(o,this.target);t===4&&(u=Ci(u,this.pose.minJoint<.12?2.4:this.mode==="stride"?3.2:3.3)),t===3&&(u=Ci(u,this.symmetric?2.4:1.65)),this.loose&&t>=5&&(u=Ci(u,2.35));let h=this.symmetric?.036:.1;if(this.turning){let p=n<h&&this.tilt<.13&&this.jointMargin>.025&&!this.capture&&c>l;this.aligned=p?this.aligned+Tt:0,this.symmetric&&r<.6&&!this.clocking&&c>l&&n>h&&this.pivot(),this.aligned>.18&&(this.clocking&&(this.switchClock(this.primary),this.clocking=!1),this.turning=!1)}if(this.turning?(this.ramp=Ci(u,t===3?this.mode==="strider"?.2:.28:t===4?.9:1.45),this.stage=c<l?"Catch":"Align"):(this.ramp=Ci(u,this.ramp+Tt*1.6),this.stage=u<.01?"Brake":this.ramp+.05<u||r+.15<u?"Accelerate":"Cruise"),this.limitSpeed=this.ramp,this.cap=this.ramp,this.turning&&!this.capture){let p=this.symmetric?.2:t===4?gt(this.pose.minJoint+.078,.14,.36):.35;this.heading=this.ang+gt(on(this.aimYaw-this.ang),-p/1.6,p/1.6),this.symmetric&&(r>.65||Oa(on(this.ang-this.actualYaw))>.23&&n>h)&&(this.heading=this.ang)}super.path(),!this.capture&&this.turning&&(this.heading=this.aimYaw),this.cap=o}};var Hy=(async function(i={}){var e,t=i,n=typeof window=="object",r=typeof WorkerGlobalScope<"u",o=typeof process=="object"&&process.versions?.node&&process.type!="renderer",c=!n&&!o&&!r;if(o){let{createRequire:s}=await import("module");var l=s(import.meta.url)}var u=[],h="./this.program",p=(s,a)=>{throw a},d=import.meta.url,m="";function g(s){return t.locateFile?t.locateFile(s,m):m+s}var x,b;if(o){if(!(typeof process=="object"&&process.versions?.node&&process.type!="renderer"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");var y=process.versions.node,v=y.split(".").slice(0,3);if(v=v[0]*1e4+v[1]*100+v[2].split("-")[0]*1,v<16e4)throw new Error("This emscripten-generated code requires node v16.0.0 (detected v"+y+")");var T=l("fs");d.startsWith("file:")&&(m=l("path").dirname(l("url").fileURLToPath(d))+"/"),b=a=>{a=R(a)?new URL(a):a;var f=T.readFileSync(a);return F(Buffer.isBuffer(f)),f},x=async(a,f=!0)=>{a=R(a)?new URL(a):a;var _=T.readFileSync(a,f?void 0:"utf8");return F(f?Buffer.isBuffer(_):typeof _=="string"),_},process.argv.length>1&&(h=process.argv[1].replace(/\\/g,"/")),u=process.argv.slice(2),p=(a,f)=>{throw process.exitCode=a,f}}else if(c){if(typeof process=="object"&&process.versions?.node&&process.type!="renderer"||typeof window=="object"||typeof WorkerGlobalScope<"u")throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)")}else if(n||r){try{m=new URL(".",d).href}catch{}if(!(typeof window=="object"||typeof WorkerGlobalScope<"u"))throw new Error("not compiled for this environment (did you build to HTML and try to run it not on the web, or set ENVIRONMENT to something - like node - and run it someplace else - like on the web?)");r&&(b=s=>{var a=new XMLHttpRequest;return a.open("GET",s,!1),a.responseType="arraybuffer",a.send(null),new Uint8Array(a.response)}),x=async s=>{if(R(s))return new Promise((f,_)=>{var S=new XMLHttpRequest;S.open("GET",s,!0),S.responseType="arraybuffer",S.onload=()=>{if(S.status==200||S.status==0&&S.response){f(S.response);return}_(S.status)},S.onerror=_,S.send(null)});var a=await fetch(s,{credentials:"same-origin"});if(a.ok)return a.arrayBuffer();throw new Error(a.status+" : "+a.url)}}else throw new Error("environment detection error");var E=console.log.bind(console),M=console.error.bind(console);F(!c,"shell environment detected but not enabled at build time.  Add `shell` to `-sENVIRONMENT` to enable.");var P;typeof WebAssembly!="object"&&M("no native wasm support detected");var C=!1,O;function F(s,a){s||oe("Assertion failed"+(a?": "+a:""))}var R=s=>s.startsWith("file://");function A(){var s=Kl();F((s&3)==0),s==0&&(s+=4),Pe[s>>2]=34821223,Pe[s+4>>2]=2310721022,Pe[0]=1668509029}function B(){if(!C){var s=Kl();s==0&&(s+=4);var a=Pe[s>>2],f=Pe[s+4>>2];(a!=34821223||f!=2310721022)&&oe(`Stack overflow! Stack cookie has been overwritten at ${Ve(s)}, expected hex dwords 0x89BACDFE and 0x2135467, but received ${Ve(f)} ${Ve(a)}`),Pe[0]!=1668509029&&oe("Runtime error: The application has corrupted its heap memory area (address zero)!")}}class N extends Error{}class G extends N{}class X extends N{constructor(a){super(a),this.excPtr=a;let f=Nf(a);this.name=f[0],this.message=f[1]}}var Y=!0;(()=>{var s=new Int16Array(1),a=new Int8Array(s.buffer);if(s[0]=25459,a[0]!==115||a[1]!==99)throw"Runtime error: expected the system to be little-endian! (Run with -sSUPPORT_BIG_ENDIAN to bypass)"})();function q(s){Object.getOwnPropertyDescriptor(t,s)||Object.defineProperty(t,s,{configurable:!0,set(){oe(`Attempt to set \`Module.${s}\` after it has already been processed.  This can happen, for example, when code is injected via '--post-js' rather than '--pre-js'`)}})}function $(s){return()=>F(!1,`call to '${s}' via reference taken before Wasm module initialization`)}function H(s){Object.getOwnPropertyDescriptor(t,s)&&oe(`\`Module.${s}\` was supplied but \`${s}\` not included in INCOMING_MODULE_JS_API`)}function K(s){return s==="FS_createPath"||s==="FS_createDataFile"||s==="FS_createPreloadedFile"||s==="FS_unlink"||s==="addRunDependency"||s==="FS_createLazyFile"||s==="FS_createDevice"||s==="removeRunDependency"}function re(s,a){typeof globalThis<"u"&&!Object.getOwnPropertyDescriptor(globalThis,s)&&Object.defineProperty(globalThis,s,{configurable:!0,get(){a()}})}function ge(s,a){re(s,()=>{pt(`\`${s}\` is not longer defined by emscripten. ${a}`)})}ge("buffer","Please use HEAP8.buffer or wasmMemory.buffer"),ge("asm","Please use wasmExports instead");function Ne(s){re(s,()=>{var a=`\`${s}\` is a library symbol and not included by default; add it to your library.js __deps or to DEFAULT_LIBRARY_FUNCS_TO_INCLUDE on the command line`,f=s;f.startsWith("_")||(f="$"+s),a+=` (e.g. -sDEFAULT_LIBRARY_FUNCS_TO_INCLUDE='${f}')`,K(s)&&(a+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),pt(a)}),qe(s)}function qe(s){Object.getOwnPropertyDescriptor(t,s)||Object.defineProperty(t,s,{configurable:!0,get(){var a=`'${s}' was not exported. add it to EXPORTED_RUNTIME_METHODS (see the Emscripten FAQ)`;K(s)&&(a+=". Alternatively, forcing filesystem support (-sFORCE_FILESYSTEM) can export this for you"),oe(a)}})}var ot,et,he,ce,be,De,Ce,me,Pe,W,at,Ge,je,ze=!1;function At(){var s=he.buffer;ce=new Int8Array(s),De=new Int16Array(s),be=new Uint8Array(s),Ce=new Uint16Array(s),me=new Int32Array(s),Pe=new Uint32Array(s),W=new Float32Array(s),at=new Float64Array(s),Ge=new BigInt64Array(s),je=new BigUint64Array(s)}F(typeof Int32Array<"u"&&typeof Float64Array<"u"&&Int32Array.prototype.subarray!=null&&Int32Array.prototype.set!=null,"JS engine does not provide full typed array support");function Be(){if(t.preRun)for(typeof t.preRun=="function"&&(t.preRun=[t.preRun]);t.preRun.length;)Me(t.preRun.shift());q("preRun"),Z(He)}function ht(){F(!ze),ze=!0,B(),!t.noFSInit&&!I.initialized&&I.init(),st.init(),Dr.__wasm_call_ctors(),I.ignorePermissions=!1}function Vt(){if(B(),t.postRun)for(typeof t.postRun=="function"&&(t.postRun=[t.postRun]);t.postRun.length;)Re(t.postRun.shift());q("postRun"),Z(Ee)}var Ct=0,V=null,U={},ie=null;function pe(s){Ct++,t.monitorRunDependencies?.(Ct),s?(F(!U[s]),U[s]=1,ie===null&&typeof setInterval<"u"&&(ie=setInterval(()=>{if(C){clearInterval(ie),ie=null;return}var a=!1;for(var f in U)a||(a=!0,M("still waiting on run dependencies:")),M(`dependency: ${f}`);a&&M("(end of list)")},1e4))):M("warning: run dependency added without ID")}function ye(s){if(Ct--,t.monitorRunDependencies?.(Ct),s?(F(U[s]),delete U[s]):M("warning: run dependency removed without ID"),Ct==0&&(ie!==null&&(clearInterval(ie),ie=null),V)){var a=V;V=null,a()}}function oe(s){t.onAbort?.(s),s="Aborted("+s+")",M(s),C=!0;var a=new WebAssembly.RuntimeError(s);throw et?.(a),a}function ke(s,a){return(...f)=>{F(ze,`native function \`${s}\` called before runtime initialization`);var _=Dr[s];return F(_,`exported native function \`${s}\` not found`),F(f.length<=a,`native function \`${s}\` called with ${f.length} args but expects ${a}`),_(...f)}}var Ae;function $e(){return t.locateFile?g("mujoco.wasm"):new URL("mujoco.wasm",import.meta.url).href}function Ye(s){if(s==Ae&&P)return new Uint8Array(P);if(b)return b(s);throw"both async and sync fetching of the wasm failed"}async function Te(s){if(!P)try{var a=await x(s);return new Uint8Array(a)}catch{}return Ye(s)}async function Ue(s,a){try{var f=await Te(s),_=await WebAssembly.instantiate(f,a);return _}catch(S){M(`failed to asynchronously prepare wasm: ${S}`),R(Ae)&&M(`warning: Loading from a file URI (${Ae}) is not supported in most browsers. See https://emscripten.org/docs/getting_started/FAQ.html#how-do-i-run-a-local-webserver-for-testing-why-does-my-program-stall-in-downloading-or-preparing`),oe(S)}}async function rt(s,a,f){if(!s&&typeof WebAssembly.instantiateStreaming=="function"&&!R(a)&&!o)try{var _=fetch(a,{credentials:"same-origin"}),S=await WebAssembly.instantiateStreaming(_,f);return S}catch(w){M(`wasm streaming compile failed: ${w}`),M("falling back to ArrayBuffer instantiation")}return Ue(a,f)}function Ze(){return{env:Yf,wasi_snapshot_preview1:Yf}}async function Fe(){function s(D,L){return Dr=D.exports,he=Dr.memory,F(he,"memory not found in wasm exports"),At(),pa=Dr.__indirect_function_table,F(pa,"table not found in wasm exports"),a_(Dr),ye("wasm-instantiate"),Dr}pe("wasm-instantiate");var a=t;function f(D){return F(t===a,"the Module object should not be replaced during async compilation - perhaps the order of HTML elements is wrong?"),a=null,s(D.instance)}var _=Ze();if(t.instantiateWasm)return new Promise((D,L)=>{try{t.instantiateWasm(_,(z,J)=>{D(s(z,J))})}catch(z){M(`Module.instantiateWasm callback failed with error: ${z}`),L(z)}});Ae??=$e();var S=await rt(P,Ae,_),w=f(S);return w}class ct{name="ExitStatus";constructor(a){this.message=`Program terminated with exit(${a})`,this.status=a}}var Z=s=>{for(;s.length>0;)s.shift()(t)},Ee=[],Re=s=>Ee.push(s),He=[],Me=s=>He.push(s),_e=!0,Ve=s=>(F(typeof s=="number"),s>>>=0,"0x"+s.toString(16).padStart(8,"0")),se=s=>Hf(s),ue=()=>Wf(),pt=s=>{pt.shown||={},pt.shown[s]||(pt.shown[s]=1,o&&(s="warning: "+s),M(s))},Vn=typeof TextDecoder<"u"?new TextDecoder:void 0,Kt=(s,a=0,f=NaN)=>{for(var _=a+f,S=a;s[S]&&!(S>=_);)++S;if(S-a>16&&s.buffer&&Vn)return Vn.decode(s.subarray(a,S));for(var w="";a<S;){var D=s[a++];if(!(D&128)){w+=String.fromCharCode(D);continue}var L=s[a++]&63;if((D&224)==192){w+=String.fromCharCode((D&31)<<6|L);continue}var z=s[a++]&63;if((D&240)==224?D=(D&15)<<12|L<<6|z:((D&248)!=240&&pt("Invalid UTF-8 leading byte "+Ve(D)+" encountered when deserializing a UTF-8 string in wasm memory to a JS string!"),D=(D&7)<<18|L<<12|z<<6|s[a++]&63),D<65536)w+=String.fromCharCode(D);else{var J=D-65536;w+=String.fromCharCode(55296|J>>10,56320|J&1023)}}return w},Hn=(s,a)=>(F(typeof s=="number",`UTF8ToString expects a number (got ${typeof s})`),s?Kt(be,s,a):""),Oi=(s,a,f,_)=>oe(`Assertion failed: ${Hn(s)}, at: `+[a?Hn(a):"unknown filename",f,_?Hn(_):"unknown function"]),In=[],wr=0,ia=s=>{var a=new Er(s);return a.get_caught()||(a.set_caught(!0),wr--),a.set_rethrown(!1),In.push(a),xa(s),$f(s)},ts=()=>{if(!In.length)return 0;var s=In[In.length-1];return xa(s.excPtr),s.excPtr},Gn=0,ns=()=>{xe(0,0),F(In.length>0);var s=In.pop();Ql(s.excPtr),Gn=0};class Er{constructor(a){this.excPtr=a,this.ptr=a-24}set_type(a){Pe[this.ptr+4>>2]=a}get_type(){return Pe[this.ptr+4>>2]}set_destructor(a){Pe[this.ptr+8>>2]=a}get_destructor(){return Pe[this.ptr+8>>2]}set_caught(a){a=a?1:0,ce[this.ptr+12]=a}get_caught(){return ce[this.ptr+12]!=0}set_rethrown(a){a=a?1:0,ce[this.ptr+13]=a}get_rethrown(){return ce[this.ptr+13]!=0}init(a,f){this.set_adjusted_ptr(0),this.set_type(a),this.set_destructor(f)}set_adjusted_ptr(a){Pe[this.ptr+16>>2]=a}get_adjusted_ptr(){return Pe[this.ptr+16>>2]}}var Tr=s=>zf(s),Js=s=>{var a=Gn?.excPtr;if(!a)return Tr(0),0;var f=new Er(a);f.set_adjusted_ptr(a);var _=f.get_type();if(!_)return Tr(0),a;for(var S of s){if(S===0||S===_)break;var w=f.ptr+16;if(qf(S,_,w))return Tr(S),a}return Tr(_),a},Nl=()=>Js([]),Ol=s=>Js([s]),kl=(s,a)=>Js([s,a]),ra=()=>{var s=In.pop();s||oe("no exception to throw");var a=s.excPtr;throw s.get_rethrown()||(In.push(s),s.set_rethrown(!0),s.set_caught(!1),wr++),Gn=new X(a),Gn},Bl=s=>{if(s){var a=new Er(s);In.push(a),a.set_rethrown(!0),ra()}},k=(s,a,f)=>{var _=new Er(s);throw _.init(a,f),Gn=new X(s),wr++,Gn},Q=()=>wr,ae=s=>{throw Gn||(Gn=new X(s)),Gn},te={isAbs:s=>s.charAt(0)==="/",splitPath:s=>{var a=/^(\/?|)([\s\S]*?)((?:\.{1,2}|[^\/]+?|)(\.[^.\/]*|))(?:[\/]*)$/;return a.exec(s).slice(1)},normalizeArray:(s,a)=>{for(var f=0,_=s.length-1;_>=0;_--){var S=s[_];S==="."?s.splice(_,1):S===".."?(s.splice(_,1),f++):f&&(s.splice(_,1),f--)}if(a)for(;f;f--)s.unshift("..");return s},normalize:s=>{var a=te.isAbs(s),f=s.slice(-1)==="/";return s=te.normalizeArray(s.split("/").filter(_=>!!_),!a).join("/"),!s&&!a&&(s="."),s&&f&&(s+="/"),(a?"/":"")+s},dirname:s=>{var a=te.splitPath(s),f=a[0],_=a[1];return!f&&!_?".":(_&&(_=_.slice(0,-1)),f+_)},basename:s=>s&&s.match(/([^\/]+|\/)\/*$/)[1],join:(...s)=>te.normalize(s.join("/")),join2:(s,a)=>te.normalize(s+"/"+a)},ee=()=>{if(o){var s=l("crypto");return a=>s.randomFillSync(a)}return a=>crypto.getRandomValues(a)},we=s=>{(we=ee())(s)},Ie={resolve:(...s)=>{for(var a="",f=!1,_=s.length-1;_>=-1&&!f;_--){var S=_>=0?s[_]:I.cwd();if(typeof S!="string")throw new TypeError("Arguments to path.resolve must be strings");if(!S)return"";a=S+"/"+a,f=te.isAbs(S)}return a=te.normalizeArray(a.split("/").filter(w=>!!w),!f).join("/"),(f?"/":"")+a||"."},relative:(s,a)=>{s=Ie.resolve(s).slice(1),a=Ie.resolve(a).slice(1);function f(J){for(var ne=0;ne<J.length&&J[ne]==="";ne++);for(var le=J.length-1;le>=0&&J[le]==="";le--);return ne>le?[]:J.slice(ne,le-ne+1)}for(var _=f(s.split("/")),S=f(a.split("/")),w=Math.min(_.length,S.length),D=w,L=0;L<w;L++)if(_[L]!==S[L]){D=L;break}for(var z=[],L=D;L<_.length;L++)z.push("..");return z=z.concat(S.slice(D)),z.join("/")}},We=[],Oe=s=>{for(var a=0,f=0;f<s.length;++f){var _=s.charCodeAt(f);_<=127?a++:_<=2047?a+=2:_>=55296&&_<=57343?(a+=4,++f):a+=3}return a},nt=(s,a,f,_)=>{if(F(typeof s=="string",`stringToUTF8Array expects a string (got ${typeof s})`),!(_>0))return 0;for(var S=f,w=f+_-1,D=0;D<s.length;++D){var L=s.codePointAt(D);if(L<=127){if(f>=w)break;a[f++]=L}else if(L<=2047){if(f+1>=w)break;a[f++]=192|L>>6,a[f++]=128|L&63}else if(L<=65535){if(f+2>=w)break;a[f++]=224|L>>12,a[f++]=128|L>>6&63,a[f++]=128|L&63}else{if(f+3>=w)break;L>1114111&&pt("Invalid Unicode code point "+Ve(L)+" encountered when serializing a JS string to a UTF-8 string in wasm memory! (Valid unicode code points should be in range 0-0x10FFFF)."),a[f++]=240|L>>18,a[f++]=128|L>>12&63,a[f++]=128|L>>6&63,a[f++]=128|L&63,D++}}return a[f]=0,f-S},it=(s,a,f)=>{var _=f>0?f:Oe(s)+1,S=new Array(_),w=nt(s,S,0,S.length);return a&&(S.length=w),S},Ke=()=>{if(!We.length){var s=null;if(o){var a=256,f=Buffer.alloc(a),_=0,S=process.stdin.fd;try{_=T.readSync(S,f,0,a)}catch(w){if(w.toString().includes("EOF"))_=0;else throw w}_>0&&(s=f.slice(0,_).toString("utf-8"))}else typeof window<"u"&&typeof window.prompt=="function"&&(s=window.prompt("Input: "),s!==null&&(s+=`
`));if(!s)return null;We=it(s,!0)}return We.shift()},st={ttys:[],init(){},shutdown(){},register(s,a){st.ttys[s]={input:[],output:[],ops:a},I.registerDevice(s,st.stream_ops)},stream_ops:{open(s){var a=st.ttys[s.node.rdev];if(!a)throw new I.ErrnoError(43);s.tty=a,s.seekable=!1},close(s){s.tty.ops.fsync(s.tty)},fsync(s){s.tty.ops.fsync(s.tty)},read(s,a,f,_,S){if(!s.tty||!s.tty.ops.get_char)throw new I.ErrnoError(60);for(var w=0,D=0;D<_;D++){var L;try{L=s.tty.ops.get_char(s.tty)}catch{throw new I.ErrnoError(29)}if(L===void 0&&w===0)throw new I.ErrnoError(6);if(L==null)break;w++,a[f+D]=L}return w&&(s.node.atime=Date.now()),w},write(s,a,f,_,S){if(!s.tty||!s.tty.ops.put_char)throw new I.ErrnoError(60);try{for(var w=0;w<_;w++)s.tty.ops.put_char(s.tty,a[f+w])}catch{throw new I.ErrnoError(29)}return _&&(s.node.mtime=s.node.ctime=Date.now()),w}},default_tty_ops:{get_char(s){return Ke()},put_char(s,a){a===null||a===10?(E(Kt(s.output)),s.output=[]):a!=0&&s.output.push(a)},fsync(s){s.output?.length>0&&(E(Kt(s.output)),s.output=[])},ioctl_tcgets(s){return{c_iflag:25856,c_oflag:5,c_cflag:191,c_lflag:35387,c_cc:[3,28,127,21,4,0,1,0,17,19,26,0,18,15,23,22,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}},ioctl_tcsets(s,a,f){return 0},ioctl_tiocgwinsz(s){return[24,80]}},default_tty1_ops:{put_char(s,a){a===null||a===10?(M(Kt(s.output)),s.output=[]):a!=0&&s.output.push(a)},fsync(s){s.output?.length>0&&(M(Kt(s.output)),s.output=[])}}},Mt=s=>{oe("internal error: mmapAlloc called but `emscripten_builtin_memalign` native symbol not exported")},Xe={ops_table:null,mount(s){return Xe.createNode(null,"/",16895,0)},createNode(s,a,f,_){if(I.isBlkdev(f)||I.isFIFO(f))throw new I.ErrnoError(63);Xe.ops_table||={dir:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr,lookup:Xe.node_ops.lookup,mknod:Xe.node_ops.mknod,rename:Xe.node_ops.rename,unlink:Xe.node_ops.unlink,rmdir:Xe.node_ops.rmdir,readdir:Xe.node_ops.readdir,symlink:Xe.node_ops.symlink},stream:{llseek:Xe.stream_ops.llseek}},file:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr},stream:{llseek:Xe.stream_ops.llseek,read:Xe.stream_ops.read,write:Xe.stream_ops.write,mmap:Xe.stream_ops.mmap,msync:Xe.stream_ops.msync}},link:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr,readlink:Xe.node_ops.readlink},stream:{}},chrdev:{node:{getattr:Xe.node_ops.getattr,setattr:Xe.node_ops.setattr},stream:I.chrdev_stream_ops}};var S=I.createNode(s,a,f,_);return I.isDir(S.mode)?(S.node_ops=Xe.ops_table.dir.node,S.stream_ops=Xe.ops_table.dir.stream,S.contents={}):I.isFile(S.mode)?(S.node_ops=Xe.ops_table.file.node,S.stream_ops=Xe.ops_table.file.stream,S.usedBytes=0,S.contents=null):I.isLink(S.mode)?(S.node_ops=Xe.ops_table.link.node,S.stream_ops=Xe.ops_table.link.stream):I.isChrdev(S.mode)&&(S.node_ops=Xe.ops_table.chrdev.node,S.stream_ops=Xe.ops_table.chrdev.stream),S.atime=S.mtime=S.ctime=Date.now(),s&&(s.contents[a]=S,s.atime=s.mtime=s.ctime=S.atime),S},getFileDataAsTypedArray(s){return s.contents?s.contents.subarray?s.contents.subarray(0,s.usedBytes):new Uint8Array(s.contents):new Uint8Array(0)},expandFileStorage(s,a){var f=s.contents?s.contents.length:0;if(!(f>=a)){var _=1024*1024;a=Math.max(a,f*(f<_?2:1.125)>>>0),f!=0&&(a=Math.max(a,256));var S=s.contents;s.contents=new Uint8Array(a),s.usedBytes>0&&s.contents.set(S.subarray(0,s.usedBytes),0)}},resizeFileStorage(s,a){if(s.usedBytes!=a)if(a==0)s.contents=null,s.usedBytes=0;else{var f=s.contents;s.contents=new Uint8Array(a),f&&s.contents.set(f.subarray(0,Math.min(a,s.usedBytes))),s.usedBytes=a}},node_ops:{getattr(s){var a={};return a.dev=I.isChrdev(s.mode)?s.id:1,a.ino=s.id,a.mode=s.mode,a.nlink=1,a.uid=0,a.gid=0,a.rdev=s.rdev,I.isDir(s.mode)?a.size=4096:I.isFile(s.mode)?a.size=s.usedBytes:I.isLink(s.mode)?a.size=s.link.length:a.size=0,a.atime=new Date(s.atime),a.mtime=new Date(s.mtime),a.ctime=new Date(s.ctime),a.blksize=4096,a.blocks=Math.ceil(a.size/a.blksize),a},setattr(s,a){for(let f of["mode","atime","mtime","ctime"])a[f]!=null&&(s[f]=a[f]);a.size!==void 0&&Xe.resizeFileStorage(s,a.size)},lookup(s,a){throw new I.ErrnoError(44)},mknod(s,a,f,_){return Xe.createNode(s,a,f,_)},rename(s,a,f){var _;try{_=I.lookupNode(a,f)}catch{}if(_){if(I.isDir(s.mode))for(var S in _.contents)throw new I.ErrnoError(55);I.hashRemoveNode(_)}delete s.parent.contents[s.name],a.contents[f]=s,s.name=f,a.ctime=a.mtime=s.parent.ctime=s.parent.mtime=Date.now()},unlink(s,a){delete s.contents[a],s.ctime=s.mtime=Date.now()},rmdir(s,a){var f=I.lookupNode(s,a);for(var _ in f.contents)throw new I.ErrnoError(55);delete s.contents[a],s.ctime=s.mtime=Date.now()},readdir(s){return[".","..",...Object.keys(s.contents)]},symlink(s,a,f){var _=Xe.createNode(s,a,41471,0);return _.link=f,_},readlink(s){if(!I.isLink(s.mode))throw new I.ErrnoError(28);return s.link}},stream_ops:{read(s,a,f,_,S){var w=s.node.contents;if(S>=s.node.usedBytes)return 0;var D=Math.min(s.node.usedBytes-S,_);if(F(D>=0),D>8&&w.subarray)a.set(w.subarray(S,S+D),f);else for(var L=0;L<D;L++)a[f+L]=w[S+L];return D},write(s,a,f,_,S,w){if(F(!(a instanceof ArrayBuffer)),a.buffer===ce.buffer&&(w=!1),!_)return 0;var D=s.node;if(D.mtime=D.ctime=Date.now(),a.subarray&&(!D.contents||D.contents.subarray)){if(w)return F(S===0,"canOwn must imply no weird position inside the file"),D.contents=a.subarray(f,f+_),D.usedBytes=_,_;if(D.usedBytes===0&&S===0)return D.contents=a.slice(f,f+_),D.usedBytes=_,_;if(S+_<=D.usedBytes)return D.contents.set(a.subarray(f,f+_),S),_}if(Xe.expandFileStorage(D,S+_),D.contents.subarray&&a.subarray)D.contents.set(a.subarray(f,f+_),S);else for(var L=0;L<_;L++)D.contents[S+L]=a[f+L];return D.usedBytes=Math.max(D.usedBytes,S+_),_},llseek(s,a,f){var _=a;if(f===1?_+=s.position:f===2&&I.isFile(s.node.mode)&&(_+=s.node.usedBytes),_<0)throw new I.ErrnoError(28);return _},mmap(s,a,f,_,S){if(!I.isFile(s.node.mode))throw new I.ErrnoError(43);var w,D,L=s.node.contents;if(!(S&2)&&L&&L.buffer===ce.buffer)D=!1,w=L.byteOffset;else{if(D=!0,w=Mt(a),!w)throw new I.ErrnoError(48);L&&((f>0||f+a<L.length)&&(L.subarray?L=L.subarray(f,f+a):L=Array.prototype.slice.call(L,f,f+a)),ce.set(L,w))}return{ptr:w,allocated:D}},msync(s,a,f,_,S){return Xe.stream_ops.write(s,a,0,_,f,!1),0}}},Ft=async s=>{var a=await x(s);return F(a,`Loading data file "${s}" failed (no arrayBuffer).`),new Uint8Array(a)},Et=(...s)=>I.createDataFile(...s),tt=s=>{for(var a=s;;){if(!U[s])return s;s=a+Math.random()}},Lt=[],St=(s,a,f,_)=>{typeof Browser<"u"&&Browser.init();var S=!1;return Lt.forEach(w=>{S||w.canHandle(a)&&(w.handle(s,a,f,_),S=!0)}),S},ln=(s,a,f,_,S,w,D,L,z,J)=>{var ne=a?Ie.resolve(te.join2(s,a)):s,le=tt(`cp ${ne}`);function de(fe){function ve(Qe){J?.(),L||Et(s,a,Qe,_,S,z),w?.(),ye(le)}St(fe,ne,ve,()=>{D?.(),ye(le)})||ve(fe)}pe(le),typeof f=="string"?Ft(f).then(de,D):de(f)},sr=s=>{var a={r:0,"r+":2,w:577,"w+":578,a:1089,"a+":1090},f=a[s];if(typeof f>"u")throw new Error(`Unknown file open mode: ${s}`);return f},Qt=(s,a)=>{var f=0;return s&&(f|=365),a&&(f|=146),f},Ar=s=>Hn(Bf(s)),Ut={EPERM:63,ENOENT:44,ESRCH:71,EINTR:27,EIO:29,ENXIO:60,E2BIG:1,ENOEXEC:45,EBADF:8,ECHILD:12,EAGAIN:6,EWOULDBLOCK:6,ENOMEM:48,EACCES:2,EFAULT:21,ENOTBLK:105,EBUSY:10,EEXIST:20,EXDEV:75,ENODEV:43,ENOTDIR:54,EISDIR:31,EINVAL:28,ENFILE:41,EMFILE:33,ENOTTY:59,ETXTBSY:74,EFBIG:22,ENOSPC:51,ESPIPE:70,EROFS:69,EMLINK:34,EPIPE:64,EDOM:18,ERANGE:68,ENOMSG:49,EIDRM:24,ECHRNG:106,EL2NSYNC:156,EL3HLT:107,EL3RST:108,ELNRNG:109,EUNATCH:110,ENOCSI:111,EL2HLT:112,EDEADLK:16,ENOLCK:46,EBADE:113,EBADR:114,EXFULL:115,ENOANO:104,EBADRQC:103,EBADSLT:102,EDEADLOCK:16,EBFONT:101,ENOSTR:100,ENODATA:116,ETIME:117,ENOSR:118,ENONET:119,ENOPKG:120,EREMOTE:121,ENOLINK:47,EADV:122,ESRMNT:123,ECOMM:124,EPROTO:65,EMULTIHOP:36,EDOTDOT:125,EBADMSG:9,ENOTUNIQ:126,EBADFD:127,EREMCHG:128,ELIBACC:129,ELIBBAD:130,ELIBSCN:131,ELIBMAX:132,ELIBEXEC:133,ENOSYS:52,ENOTEMPTY:55,ENAMETOOLONG:37,ELOOP:32,EOPNOTSUPP:138,EPFNOSUPPORT:139,ECONNRESET:15,ENOBUFS:42,EAFNOSUPPORT:5,EPROTOTYPE:67,ENOTSOCK:57,ENOPROTOOPT:50,ESHUTDOWN:140,ECONNREFUSED:14,EADDRINUSE:3,ECONNABORTED:13,ENETUNREACH:40,ENETDOWN:38,ETIMEDOUT:73,EHOSTDOWN:142,EHOSTUNREACH:23,EINPROGRESS:26,EALREADY:7,EDESTADDRREQ:17,EMSGSIZE:35,EPROTONOSUPPORT:66,ESOCKTNOSUPPORT:137,EADDRNOTAVAIL:4,ENETRESET:39,EISCONN:30,ENOTCONN:53,ETOOMANYREFS:141,EUSERS:136,EDQUOT:19,ESTALE:72,ENOTSUP:138,ENOMEDIUM:148,EILSEQ:25,EOVERFLOW:61,ECANCELED:11,ENOTRECOVERABLE:56,EOWNERDEAD:62,ESTRPIPE:135},I={root:null,mounts:[],devices:{},streams:[],nextInode:1,nameTable:null,currentPath:"/",initialized:!1,ignorePermissions:!0,filesystems:null,syncFSRequests:0,readFiles:{},ErrnoError:class extends Error{name="ErrnoError";constructor(s){super(ze?Ar(s):""),this.errno=s;for(var a in Ut)if(Ut[a]===s){this.code=a;break}}},FSStream:class{shared={};get object(){return this.node}set object(s){this.node=s}get isRead(){return(this.flags&2097155)!==1}get isWrite(){return(this.flags&2097155)!==0}get isAppend(){return this.flags&1024}get flags(){return this.shared.flags}set flags(s){this.shared.flags=s}get position(){return this.shared.position}set position(s){this.shared.position=s}},FSNode:class{node_ops={};stream_ops={};readMode=365;writeMode=146;mounted=null;constructor(s,a,f,_){s||(s=this),this.parent=s,this.mount=s.mount,this.id=I.nextInode++,this.name=a,this.mode=f,this.rdev=_,this.atime=this.mtime=this.ctime=Date.now()}get read(){return(this.mode&this.readMode)===this.readMode}set read(s){s?this.mode|=this.readMode:this.mode&=~this.readMode}get write(){return(this.mode&this.writeMode)===this.writeMode}set write(s){s?this.mode|=this.writeMode:this.mode&=~this.writeMode}get isFolder(){return I.isDir(this.mode)}get isDevice(){return I.isChrdev(this.mode)}},lookupPath(s,a={}){if(!s)throw new I.ErrnoError(44);a.follow_mount??=!0,te.isAbs(s)||(s=I.cwd()+"/"+s);e:for(var f=0;f<40;f++){for(var _=s.split("/").filter(J=>!!J),S=I.root,w="/",D=0;D<_.length;D++){var L=D===_.length-1;if(L&&a.parent)break;if(_[D]!=="."){if(_[D]===".."){if(w=te.dirname(w),I.isRoot(S)){s=w+"/"+_.slice(D+1).join("/");continue e}else S=S.parent;continue}w=te.join2(w,_[D]);try{S=I.lookupNode(S,_[D])}catch(J){if(J?.errno===44&&L&&a.noent_okay)return{path:w};throw J}if(I.isMountpoint(S)&&(!L||a.follow_mount)&&(S=S.mounted.root),I.isLink(S.mode)&&(!L||a.follow)){if(!S.node_ops.readlink)throw new I.ErrnoError(52);var z=S.node_ops.readlink(S);te.isAbs(z)||(z=te.dirname(w)+"/"+z),s=z+"/"+_.slice(D+1).join("/");continue e}}}return{path:w,node:S}}throw new I.ErrnoError(32)},getPath(s){for(var a;;){if(I.isRoot(s)){var f=s.mount.mountpoint;return a?f[f.length-1]!=="/"?`${f}/${a}`:f+a:f}a=a?`${s.name}/${a}`:s.name,s=s.parent}},hashName(s,a){for(var f=0,_=0;_<a.length;_++)f=(f<<5)-f+a.charCodeAt(_)|0;return(s+f>>>0)%I.nameTable.length},hashAddNode(s){var a=I.hashName(s.parent.id,s.name);s.name_next=I.nameTable[a],I.nameTable[a]=s},hashRemoveNode(s){var a=I.hashName(s.parent.id,s.name);if(I.nameTable[a]===s)I.nameTable[a]=s.name_next;else for(var f=I.nameTable[a];f;){if(f.name_next===s){f.name_next=s.name_next;break}f=f.name_next}},lookupNode(s,a){var f=I.mayLookup(s);if(f)throw new I.ErrnoError(f);for(var _=I.hashName(s.id,a),S=I.nameTable[_];S;S=S.name_next){var w=S.name;if(S.parent.id===s.id&&w===a)return S}return I.lookup(s,a)},createNode(s,a,f,_){F(typeof s=="object");var S=new I.FSNode(s,a,f,_);return I.hashAddNode(S),S},destroyNode(s){I.hashRemoveNode(s)},isRoot(s){return s===s.parent},isMountpoint(s){return!!s.mounted},isFile(s){return(s&61440)===32768},isDir(s){return(s&61440)===16384},isLink(s){return(s&61440)===40960},isChrdev(s){return(s&61440)===8192},isBlkdev(s){return(s&61440)===24576},isFIFO(s){return(s&61440)===4096},isSocket(s){return(s&49152)===49152},flagsToPermissionString(s){var a=["r","w","rw"][s&3];return s&512&&(a+="w"),a},nodePermissions(s,a){return I.ignorePermissions?0:a.includes("r")&&!(s.mode&292)||a.includes("w")&&!(s.mode&146)||a.includes("x")&&!(s.mode&73)?2:0},mayLookup(s){if(!I.isDir(s.mode))return 54;var a=I.nodePermissions(s,"x");return a||(s.node_ops.lookup?0:2)},mayCreate(s,a){if(!I.isDir(s.mode))return 54;try{var f=I.lookupNode(s,a);return 20}catch{}return I.nodePermissions(s,"wx")},mayDelete(s,a,f){var _;try{_=I.lookupNode(s,a)}catch(w){return w.errno}var S=I.nodePermissions(s,"wx");if(S)return S;if(f){if(!I.isDir(_.mode))return 54;if(I.isRoot(_)||I.getPath(_)===I.cwd())return 10}else if(I.isDir(_.mode))return 31;return 0},mayOpen(s,a){return s?I.isLink(s.mode)?32:I.isDir(s.mode)&&(I.flagsToPermissionString(a)!=="r"||a&576)?31:I.nodePermissions(s,I.flagsToPermissionString(a)):44},checkOpExists(s,a){if(!s)throw new I.ErrnoError(a);return s},MAX_OPEN_FDS:4096,nextfd(){for(var s=0;s<=I.MAX_OPEN_FDS;s++)if(!I.streams[s])return s;throw new I.ErrnoError(33)},getStreamChecked(s){var a=I.getStream(s);if(!a)throw new I.ErrnoError(8);return a},getStream:s=>I.streams[s],createStream(s,a=-1){return F(a>=-1),s=Object.assign(new I.FSStream,s),a==-1&&(a=I.nextfd()),s.fd=a,I.streams[a]=s,s},closeStream(s){I.streams[s]=null},dupStream(s,a=-1){var f=I.createStream(s,a);return f.stream_ops?.dup?.(f),f},doSetAttr(s,a,f){var _=s?.stream_ops.setattr,S=_?s:a;_??=a.node_ops.setattr,I.checkOpExists(_,63),_(S,f)},chrdev_stream_ops:{open(s){var a=I.getDevice(s.node.rdev);s.stream_ops=a.stream_ops,s.stream_ops.open?.(s)},llseek(){throw new I.ErrnoError(70)}},major:s=>s>>8,minor:s=>s&255,makedev:(s,a)=>s<<8|a,registerDevice(s,a){I.devices[s]={stream_ops:a}},getDevice:s=>I.devices[s],getMounts(s){for(var a=[],f=[s];f.length;){var _=f.pop();a.push(_),f.push(..._.mounts)}return a},syncfs(s,a){typeof s=="function"&&(a=s,s=!1),I.syncFSRequests++,I.syncFSRequests>1&&M(`warning: ${I.syncFSRequests} FS.syncfs operations in flight at once, probably just doing extra work`);var f=I.getMounts(I.root.mount),_=0;function S(D){return F(I.syncFSRequests>0),I.syncFSRequests--,a(D)}function w(D){if(D)return w.errored?void 0:(w.errored=!0,S(D));++_>=f.length&&S(null)}f.forEach(D=>{if(!D.type.syncfs)return w(null);D.type.syncfs(D,s,w)})},mount(s,a,f){if(typeof s=="string")throw s;var _=f==="/",S=!f,w;if(_&&I.root)throw new I.ErrnoError(10);if(!_&&!S){var D=I.lookupPath(f,{follow_mount:!1});if(f=D.path,w=D.node,I.isMountpoint(w))throw new I.ErrnoError(10);if(!I.isDir(w.mode))throw new I.ErrnoError(54)}var L={type:s,opts:a,mountpoint:f,mounts:[]},z=s.mount(L);return z.mount=L,L.root=z,_?I.root=z:w&&(w.mounted=L,w.mount&&w.mount.mounts.push(L)),z},unmount(s){var a=I.lookupPath(s,{follow_mount:!1});if(!I.isMountpoint(a.node))throw new I.ErrnoError(28);var f=a.node,_=f.mounted,S=I.getMounts(_);Object.keys(I.nameTable).forEach(D=>{for(var L=I.nameTable[D];L;){var z=L.name_next;S.includes(L.mount)&&I.destroyNode(L),L=z}}),f.mounted=null;var w=f.mount.mounts.indexOf(_);F(w!==-1),f.mount.mounts.splice(w,1)},lookup(s,a){return s.node_ops.lookup(s,a)},mknod(s,a,f){var _=I.lookupPath(s,{parent:!0}),S=_.node,w=te.basename(s);if(!w)throw new I.ErrnoError(28);if(w==="."||w==="..")throw new I.ErrnoError(20);var D=I.mayCreate(S,w);if(D)throw new I.ErrnoError(D);if(!S.node_ops.mknod)throw new I.ErrnoError(63);return S.node_ops.mknod(S,w,a,f)},statfs(s){return I.statfsNode(I.lookupPath(s,{follow:!0}).node)},statfsStream(s){return I.statfsNode(s.node)},statfsNode(s){var a={bsize:4096,frsize:4096,blocks:1e6,bfree:5e5,bavail:5e5,files:I.nextInode,ffree:I.nextInode-1,fsid:42,flags:2,namelen:255};return s.node_ops.statfs&&Object.assign(a,s.node_ops.statfs(s.mount.opts.root)),a},create(s,a=438){return a&=4095,a|=32768,I.mknod(s,a,0)},mkdir(s,a=511){return a&=1023,a|=16384,I.mknod(s,a,0)},mkdirTree(s,a){var f=s.split("/"),_="";for(var S of f)if(S){(_||te.isAbs(s))&&(_+="/"),_+=S;try{I.mkdir(_,a)}catch(w){if(w.errno!=20)throw w}}},mkdev(s,a,f){return typeof f>"u"&&(f=a,a=438),a|=8192,I.mknod(s,a,f)},symlink(s,a){if(!Ie.resolve(s))throw new I.ErrnoError(44);var f=I.lookupPath(a,{parent:!0}),_=f.node;if(!_)throw new I.ErrnoError(44);var S=te.basename(a),w=I.mayCreate(_,S);if(w)throw new I.ErrnoError(w);if(!_.node_ops.symlink)throw new I.ErrnoError(63);return _.node_ops.symlink(_,S,s)},rename(s,a){var f=te.dirname(s),_=te.dirname(a),S=te.basename(s),w=te.basename(a),D,L,z;if(D=I.lookupPath(s,{parent:!0}),L=D.node,D=I.lookupPath(a,{parent:!0}),z=D.node,!L||!z)throw new I.ErrnoError(44);if(L.mount!==z.mount)throw new I.ErrnoError(75);var J=I.lookupNode(L,S),ne=Ie.relative(s,_);if(ne.charAt(0)!==".")throw new I.ErrnoError(28);if(ne=Ie.relative(a,f),ne.charAt(0)!==".")throw new I.ErrnoError(55);var le;try{le=I.lookupNode(z,w)}catch{}if(J!==le){var de=I.isDir(J.mode),fe=I.mayDelete(L,S,de);if(fe)throw new I.ErrnoError(fe);if(fe=le?I.mayDelete(z,w,de):I.mayCreate(z,w),fe)throw new I.ErrnoError(fe);if(!L.node_ops.rename)throw new I.ErrnoError(63);if(I.isMountpoint(J)||le&&I.isMountpoint(le))throw new I.ErrnoError(10);if(z!==L&&(fe=I.nodePermissions(L,"w"),fe))throw new I.ErrnoError(fe);I.hashRemoveNode(J);try{L.node_ops.rename(J,z,w),J.parent=z}catch(ve){throw ve}finally{I.hashAddNode(J)}}},rmdir(s){var a=I.lookupPath(s,{parent:!0}),f=a.node,_=te.basename(s),S=I.lookupNode(f,_),w=I.mayDelete(f,_,!0);if(w)throw new I.ErrnoError(w);if(!f.node_ops.rmdir)throw new I.ErrnoError(63);if(I.isMountpoint(S))throw new I.ErrnoError(10);f.node_ops.rmdir(f,_),I.destroyNode(S)},readdir(s){var a=I.lookupPath(s,{follow:!0}),f=a.node,_=I.checkOpExists(f.node_ops.readdir,54);return _(f)},unlink(s){var a=I.lookupPath(s,{parent:!0}),f=a.node;if(!f)throw new I.ErrnoError(44);var _=te.basename(s),S=I.lookupNode(f,_),w=I.mayDelete(f,_,!1);if(w)throw new I.ErrnoError(w);if(!f.node_ops.unlink)throw new I.ErrnoError(63);if(I.isMountpoint(S))throw new I.ErrnoError(10);f.node_ops.unlink(f,_),I.destroyNode(S)},readlink(s){var a=I.lookupPath(s),f=a.node;if(!f)throw new I.ErrnoError(44);if(!f.node_ops.readlink)throw new I.ErrnoError(28);return f.node_ops.readlink(f)},stat(s,a){var f=I.lookupPath(s,{follow:!a}),_=f.node,S=I.checkOpExists(_.node_ops.getattr,63);return S(_)},fstat(s){var a=I.getStreamChecked(s),f=a.node,_=a.stream_ops.getattr,S=_?a:f;return _??=f.node_ops.getattr,I.checkOpExists(_,63),_(S)},lstat(s){return I.stat(s,!0)},doChmod(s,a,f,_){I.doSetAttr(s,a,{mode:f&4095|a.mode&-4096,ctime:Date.now(),dontFollow:_})},chmod(s,a,f){var _;if(typeof s=="string"){var S=I.lookupPath(s,{follow:!f});_=S.node}else _=s;I.doChmod(null,_,a,f)},lchmod(s,a){I.chmod(s,a,!0)},fchmod(s,a){var f=I.getStreamChecked(s);I.doChmod(f,f.node,a,!1)},doChown(s,a,f){I.doSetAttr(s,a,{timestamp:Date.now(),dontFollow:f})},chown(s,a,f,_){var S;if(typeof s=="string"){var w=I.lookupPath(s,{follow:!_});S=w.node}else S=s;I.doChown(null,S,_)},lchown(s,a,f){I.chown(s,a,f,!0)},fchown(s,a,f){var _=I.getStreamChecked(s);I.doChown(_,_.node,!1)},doTruncate(s,a,f){if(I.isDir(a.mode))throw new I.ErrnoError(31);if(!I.isFile(a.mode))throw new I.ErrnoError(28);var _=I.nodePermissions(a,"w");if(_)throw new I.ErrnoError(_);I.doSetAttr(s,a,{size:f,timestamp:Date.now()})},truncate(s,a){if(a<0)throw new I.ErrnoError(28);var f;if(typeof s=="string"){var _=I.lookupPath(s,{follow:!0});f=_.node}else f=s;I.doTruncate(null,f,a)},ftruncate(s,a){var f=I.getStreamChecked(s);if(a<0||(f.flags&2097155)===0)throw new I.ErrnoError(28);I.doTruncate(f,f.node,a)},utime(s,a,f){var _=I.lookupPath(s,{follow:!0}),S=_.node,w=I.checkOpExists(S.node_ops.setattr,63);w(S,{atime:a,mtime:f})},open(s,a,f=438){if(s==="")throw new I.ErrnoError(44);a=typeof a=="string"?sr(a):a,a&64?f=f&4095|32768:f=0;var _,S;if(typeof s=="object")_=s;else{S=s.endsWith("/");var w=I.lookupPath(s,{follow:!(a&131072),noent_okay:!0});_=w.node,s=w.path}var D=!1;if(a&64)if(_){if(a&128)throw new I.ErrnoError(20)}else{if(S)throw new I.ErrnoError(31);_=I.mknod(s,f|511,0),D=!0}if(!_)throw new I.ErrnoError(44);if(I.isChrdev(_.mode)&&(a&=-513),a&65536&&!I.isDir(_.mode))throw new I.ErrnoError(54);if(!D){var L=I.mayOpen(_,a);if(L)throw new I.ErrnoError(L)}a&512&&!D&&I.truncate(_,0),a&=-131713;var z=I.createStream({node:_,path:I.getPath(_),flags:a,seekable:!0,position:0,stream_ops:_.stream_ops,ungotten:[],error:!1});return z.stream_ops.open&&z.stream_ops.open(z),D&&I.chmod(_,f&511),t.logReadFiles&&!(a&1)&&(s in I.readFiles||(I.readFiles[s]=1)),z},close(s){if(I.isClosed(s))throw new I.ErrnoError(8);s.getdents&&(s.getdents=null);try{s.stream_ops.close&&s.stream_ops.close(s)}catch(a){throw a}finally{I.closeStream(s.fd)}s.fd=null},isClosed(s){return s.fd===null},llseek(s,a,f){if(I.isClosed(s))throw new I.ErrnoError(8);if(!s.seekable||!s.stream_ops.llseek)throw new I.ErrnoError(70);if(f!=0&&f!=1&&f!=2)throw new I.ErrnoError(28);return s.position=s.stream_ops.llseek(s,a,f),s.ungotten=[],s.position},read(s,a,f,_,S){if(F(f>=0),_<0||S<0)throw new I.ErrnoError(28);if(I.isClosed(s))throw new I.ErrnoError(8);if((s.flags&2097155)===1)throw new I.ErrnoError(8);if(I.isDir(s.node.mode))throw new I.ErrnoError(31);if(!s.stream_ops.read)throw new I.ErrnoError(28);var w=typeof S<"u";if(!w)S=s.position;else if(!s.seekable)throw new I.ErrnoError(70);var D=s.stream_ops.read(s,a,f,_,S);return w||(s.position+=D),D},write(s,a,f,_,S,w){if(F(f>=0),_<0||S<0)throw new I.ErrnoError(28);if(I.isClosed(s))throw new I.ErrnoError(8);if((s.flags&2097155)===0)throw new I.ErrnoError(8);if(I.isDir(s.node.mode))throw new I.ErrnoError(31);if(!s.stream_ops.write)throw new I.ErrnoError(28);s.seekable&&s.flags&1024&&I.llseek(s,0,2);var D=typeof S<"u";if(!D)S=s.position;else if(!s.seekable)throw new I.ErrnoError(70);var L=s.stream_ops.write(s,a,f,_,S,w);return D||(s.position+=L),L},mmap(s,a,f,_,S){if((_&2)!==0&&(S&2)===0&&(s.flags&2097155)!==2)throw new I.ErrnoError(2);if((s.flags&2097155)===1)throw new I.ErrnoError(2);if(!s.stream_ops.mmap)throw new I.ErrnoError(43);if(!a)throw new I.ErrnoError(28);return s.stream_ops.mmap(s,a,f,_,S)},msync(s,a,f,_,S){return F(f>=0),s.stream_ops.msync?s.stream_ops.msync(s,a,f,_,S):0},ioctl(s,a,f){if(!s.stream_ops.ioctl)throw new I.ErrnoError(59);return s.stream_ops.ioctl(s,a,f)},readFile(s,a={}){if(a.flags=a.flags||0,a.encoding=a.encoding||"binary",a.encoding!=="utf8"&&a.encoding!=="binary")throw new Error(`Invalid encoding type "${a.encoding}"`);var f=I.open(s,a.flags),_=I.stat(s),S=_.size,w=new Uint8Array(S);return I.read(f,w,0,S,0),a.encoding==="utf8"&&(w=Kt(w)),I.close(f),w},writeFile(s,a,f={}){f.flags=f.flags||577;var _=I.open(s,f.flags,f.mode);if(typeof a=="string"&&(a=new Uint8Array(it(a,!0))),ArrayBuffer.isView(a))I.write(_,a,0,a.byteLength,void 0,f.canOwn);else throw new Error("Unsupported data type");I.close(_)},cwd:()=>I.currentPath,chdir(s){var a=I.lookupPath(s,{follow:!0});if(a.node===null)throw new I.ErrnoError(44);if(!I.isDir(a.node.mode))throw new I.ErrnoError(54);var f=I.nodePermissions(a.node,"x");if(f)throw new I.ErrnoError(f);I.currentPath=a.path},createDefaultDirectories(){I.mkdir("/tmp"),I.mkdir("/home"),I.mkdir("/home/web_user")},createDefaultDevices(){I.mkdir("/dev"),I.registerDevice(I.makedev(1,3),{read:()=>0,write:(_,S,w,D,L)=>D,llseek:()=>0}),I.mkdev("/dev/null",I.makedev(1,3)),st.register(I.makedev(5,0),st.default_tty_ops),st.register(I.makedev(6,0),st.default_tty1_ops),I.mkdev("/dev/tty",I.makedev(5,0)),I.mkdev("/dev/tty1",I.makedev(6,0));var s=new Uint8Array(1024),a=0,f=()=>(a===0&&(we(s),a=s.byteLength),s[--a]);I.createDevice("/dev","random",f),I.createDevice("/dev","urandom",f),I.mkdir("/dev/shm"),I.mkdir("/dev/shm/tmp")},createSpecialDirectories(){I.mkdir("/proc");var s=I.mkdir("/proc/self");I.mkdir("/proc/self/fd"),I.mount({mount(){var a=I.createNode(s,"fd",16895,73);return a.stream_ops={llseek:Xe.stream_ops.llseek},a.node_ops={lookup(f,_){var S=+_,w=I.getStreamChecked(S),D={parent:null,mount:{mountpoint:"fake"},node_ops:{readlink:()=>w.path},id:S+1};return D.parent=D,D},readdir(){return Array.from(I.streams.entries()).filter(([f,_])=>_).map(([f,_])=>f.toString())}},a}},{},"/proc/self/fd")},createStandardStreams(s,a,f){s?I.createDevice("/dev","stdin",s):I.symlink("/dev/tty","/dev/stdin"),a?I.createDevice("/dev","stdout",null,a):I.symlink("/dev/tty","/dev/stdout"),f?I.createDevice("/dev","stderr",null,f):I.symlink("/dev/tty1","/dev/stderr");var _=I.open("/dev/stdin",0),S=I.open("/dev/stdout",1),w=I.open("/dev/stderr",1);F(_.fd===0,`invalid handle for stdin (${_.fd})`),F(S.fd===1,`invalid handle for stdout (${S.fd})`),F(w.fd===2,`invalid handle for stderr (${w.fd})`)},staticInit(){I.nameTable=new Array(4096),I.mount(Xe,{},"/"),I.createDefaultDirectories(),I.createDefaultDevices(),I.createSpecialDirectories(),I.filesystems={MEMFS:Xe}},init(s,a,f){F(!I.initialized,"FS.init was previously called. If you want to initialize later with custom parameters, remove any earlier calls (note that one is automatically added to the generated code)"),I.initialized=!0,s??=t.stdin,a??=t.stdout,f??=t.stderr,I.createStandardStreams(s,a,f)},quit(){I.initialized=!1,jl(0);for(var s of I.streams)s&&I.close(s)},findObject(s,a){var f=I.analyzePath(s,a);return f.exists?f.object:null},analyzePath(s,a){try{var f=I.lookupPath(s,{follow:!a});s=f.path}catch{}var _={isRoot:!1,exists:!1,error:0,name:null,path:null,object:null,parentExists:!1,parentPath:null,parentObject:null};try{var f=I.lookupPath(s,{parent:!0});_.parentExists=!0,_.parentPath=f.path,_.parentObject=f.node,_.name=te.basename(s),f=I.lookupPath(s,{follow:!a}),_.exists=!0,_.path=f.path,_.object=f.node,_.name=f.node.name,_.isRoot=f.path==="/"}catch(S){_.error=S.errno}return _},createPath(s,a,f,_){s=typeof s=="string"?s:I.getPath(s);for(var S=a.split("/").reverse();S.length;){var w=S.pop();if(w){var D=te.join2(s,w);try{I.mkdir(D)}catch(L){if(L.errno!=20)throw L}s=D}}return D},createFile(s,a,f,_,S){var w=te.join2(typeof s=="string"?s:I.getPath(s),a),D=Qt(_,S);return I.create(w,D)},createDataFile(s,a,f,_,S,w){var D=a;s&&(s=typeof s=="string"?s:I.getPath(s),D=a?te.join2(s,a):s);var L=Qt(_,S),z=I.create(D,L);if(f){if(typeof f=="string"){for(var J=new Array(f.length),ne=0,le=f.length;ne<le;++ne)J[ne]=f.charCodeAt(ne);f=J}I.chmod(z,L|146);var de=I.open(z,577);I.write(de,f,0,f.length,0,w),I.close(de),I.chmod(z,L)}},createDevice(s,a,f,_){var S=te.join2(typeof s=="string"?s:I.getPath(s),a),w=Qt(!!f,!!_);I.createDevice.major??=64;var D=I.makedev(I.createDevice.major++,0);return I.registerDevice(D,{open(L){L.seekable=!1},close(L){_?.buffer?.length&&_(10)},read(L,z,J,ne,le){for(var de=0,fe=0;fe<ne;fe++){var ve;try{ve=f()}catch{throw new I.ErrnoError(29)}if(ve===void 0&&de===0)throw new I.ErrnoError(6);if(ve==null)break;de++,z[J+fe]=ve}return de&&(L.node.atime=Date.now()),de},write(L,z,J,ne,le){for(var de=0;de<ne;de++)try{_(z[J+de])}catch{throw new I.ErrnoError(29)}return ne&&(L.node.mtime=L.node.ctime=Date.now()),de}}),I.mkdev(S,w,D)},forceLoadFile(s){if(s.isDevice||s.isFolder||s.link||s.contents)return!0;if(typeof XMLHttpRequest<"u")throw new Error("Lazy loading should have been performed (contents set) in createLazyFile, but it was not. Lazy loading only works in web workers. Use --embed-file or --preload-file in emcc on the main thread.");try{s.contents=b(s.url),s.usedBytes=s.contents.length}catch{throw new I.ErrnoError(29)}},createLazyFile(s,a,f,_,S){class w{lengthKnown=!1;chunks=[];get(fe){if(!(fe>this.length-1||fe<0)){var ve=fe%this.chunkSize,Qe=fe/this.chunkSize|0;return this.getter(Qe)[ve]}}setDataGetter(fe){this.getter=fe}cacheLength(){var fe=new XMLHttpRequest;if(fe.open("HEAD",f,!1),fe.send(null),!(fe.status>=200&&fe.status<300||fe.status===304))throw new Error("Couldn't load "+f+". Status: "+fe.status);var ve=Number(fe.getResponseHeader("Content-length")),Qe,vt=(Qe=fe.getResponseHeader("Accept-Ranges"))&&Qe==="bytes",mt=(Qe=fe.getResponseHeader("Content-Encoding"))&&Qe==="gzip",Bt=1024*1024;vt||(Bt=ve);var wt=(tn,Dn)=>{if(tn>Dn)throw new Error("invalid range ("+tn+", "+Dn+") or no bytes requested!");if(Dn>ve-1)throw new Error("only "+ve+" bytes available! programmer error!");var Nt=new XMLHttpRequest;if(Nt.open("GET",f,!1),ve!==Bt&&Nt.setRequestHeader("Range","bytes="+tn+"-"+Dn),Nt.responseType="arraybuffer",Nt.overrideMimeType&&Nt.overrideMimeType("text/plain; charset=x-user-defined"),Nt.send(null),!(Nt.status>=200&&Nt.status<300||Nt.status===304))throw new Error("Couldn't load "+f+". Status: "+Nt.status);return Nt.response!==void 0?new Uint8Array(Nt.response||[]):it(Nt.responseText||"",!0)},Mn=this;Mn.setDataGetter(tn=>{var Dn=tn*Bt,Nt=(tn+1)*Bt-1;if(Nt=Math.min(Nt,ve-1),typeof Mn.chunks[tn]>"u"&&(Mn.chunks[tn]=wt(Dn,Nt)),typeof Mn.chunks[tn]>"u")throw new Error("doXHR failed!");return Mn.chunks[tn]}),(mt||!ve)&&(Bt=ve=1,ve=this.getter(0).length,Bt=ve,E("LazyFiles on gzip forces download of the whole file when length is accessed")),this._length=ve,this._chunkSize=Bt,this.lengthKnown=!0}get length(){return this.lengthKnown||this.cacheLength(),this._length}get chunkSize(){return this.lengthKnown||this.cacheLength(),this._chunkSize}}if(typeof XMLHttpRequest<"u"){if(!r)throw"Cannot do synchronous binary XHRs outside webworkers in modern browsers. Use --embed-file or --preload-file in emcc";var D=new w,L={isDevice:!1,contents:D}}else var L={isDevice:!1,url:f};var z=I.createFile(s,a,L,_,S);L.contents?z.contents=L.contents:L.url&&(z.contents=null,z.url=L.url),Object.defineProperties(z,{usedBytes:{get:function(){return this.contents.length}}});var J={},ne=Object.keys(z.stream_ops);ne.forEach(de=>{var fe=z.stream_ops[de];J[de]=(...ve)=>(I.forceLoadFile(z),fe(...ve))});function le(de,fe,ve,Qe,vt){var mt=de.node.contents;if(vt>=mt.length)return 0;var Bt=Math.min(mt.length-vt,Qe);if(F(Bt>=0),mt.slice)for(var wt=0;wt<Bt;wt++)fe[ve+wt]=mt[vt+wt];else for(var wt=0;wt<Bt;wt++)fe[ve+wt]=mt.get(vt+wt);return Bt}return J.read=(de,fe,ve,Qe,vt)=>(I.forceLoadFile(z),le(de,fe,ve,Qe,vt)),J.mmap=(de,fe,ve,Qe,vt)=>{I.forceLoadFile(z);var mt=Mt(fe);if(!mt)throw new I.ErrnoError(48);return le(de,ce,mt,fe,ve),{ptr:mt,allocated:!0}},z.stream_ops=J,z},absolutePath(){oe("FS.absolutePath has been removed; use PATH_FS.resolve instead")},createFolder(){oe("FS.createFolder has been removed; use FS.mkdir instead")},createLink(){oe("FS.createLink has been removed; use FS.symlink instead")},joinPath(){oe("FS.joinPath has been removed; use PATH.join instead")},mmapAlloc(){oe("FS.mmapAlloc has been replaced by the top level function mmapAlloc")},standardizePath(){oe("FS.standardizePath has been removed; use PATH.normalize instead")}},_t={DEFAULT_POLLMASK:5,calculateAt(s,a,f){if(te.isAbs(a))return a;var _;if(s===-100)_=I.cwd();else{var S=_t.getStreamFromFD(s);_=S.path}if(a.length==0){if(!f)throw new I.ErrnoError(44);return _}return _+"/"+a},writeStat(s,a){me[s>>2]=a.dev,me[s+4>>2]=a.mode,Pe[s+8>>2]=a.nlink,me[s+12>>2]=a.uid,me[s+16>>2]=a.gid,me[s+20>>2]=a.rdev,Ge[s+24>>3]=BigInt(a.size),me[s+32>>2]=4096,me[s+36>>2]=a.blocks;var f=a.atime.getTime(),_=a.mtime.getTime(),S=a.ctime.getTime();return Ge[s+40>>3]=BigInt(Math.floor(f/1e3)),Pe[s+48>>2]=f%1e3*1e3*1e3,Ge[s+56>>3]=BigInt(Math.floor(_/1e3)),Pe[s+64>>2]=_%1e3*1e3*1e3,Ge[s+72>>3]=BigInt(Math.floor(S/1e3)),Pe[s+80>>2]=S%1e3*1e3*1e3,Ge[s+88>>3]=BigInt(a.ino),0},writeStatFs(s,a){me[s+4>>2]=a.bsize,me[s+40>>2]=a.bsize,me[s+8>>2]=a.blocks,me[s+12>>2]=a.bfree,me[s+16>>2]=a.bavail,me[s+20>>2]=a.files,me[s+24>>2]=a.ffree,me[s+28>>2]=a.fsid,me[s+44>>2]=a.flags,me[s+36>>2]=a.namelen},doMsync(s,a,f,_,S){if(!I.isFile(a.node.mode))throw new I.ErrnoError(43);if(_&2)return 0;var w=be.slice(s,s+f);I.msync(a,w,S,f,_)},getStreamFromFD(s){var a=I.getStreamChecked(s);return a},varargs:void 0,getStr(s){var a=Hn(s);return a}};function en(s,a,f){try{var _=_t.getStreamFromFD(s);if(F(!f),_.fd===a)return-28;if(a<0||a>=I.MAX_OPEN_FDS)return-8;var S=I.getStream(a);return S&&I.close(S),I.dupStream(_,a).fd}catch(w){if(typeof I>"u"||w.name!=="ErrnoError")throw w;return-w.errno}}var Wt=()=>{F(_t.varargs!=null);var s=me[+_t.varargs>>2];return _t.varargs+=4,s},mi=Wt;function ki(s,a,f){_t.varargs=f;try{var _=_t.getStreamFromFD(s);switch(a){case 0:{var S=Wt();if(S<0)return-28;for(;I.streams[S];)S++;var w;return w=I.dupStream(_,S),w.fd}case 1:case 2:return 0;case 3:return _.flags;case 4:{var S=Wt();return _.flags|=S,0}case 12:{var S=mi(),D=0;return De[S+D>>1]=2,0}case 13:case 14:return 0}return-28}catch(L){if(typeof I>"u"||L.name!=="ErrnoError")throw L;return-L.errno}}function qm(s,a){try{return _t.writeStat(a,I.fstat(s))}catch(f){if(typeof I>"u"||f.name!=="ErrnoError")throw f;return-f.errno}}function $m(s,a,f){_t.varargs=f;try{var _=_t.getStreamFromFD(s);switch(a){case 21509:return _.tty?0:-59;case 21505:{if(!_.tty)return-59;if(_.tty.ops.ioctl_tcgets){var S=_.tty.ops.ioctl_tcgets(_),w=mi();me[w>>2]=S.c_iflag||0,me[w+4>>2]=S.c_oflag||0,me[w+8>>2]=S.c_cflag||0,me[w+12>>2]=S.c_lflag||0;for(var D=0;D<32;D++)ce[w+D+17]=S.c_cc[D]||0;return 0}return 0}case 21510:case 21511:case 21512:return _.tty?0:-59;case 21506:case 21507:case 21508:{if(!_.tty)return-59;if(_.tty.ops.ioctl_tcsets){for(var w=mi(),L=me[w>>2],z=me[w+4>>2],J=me[w+8>>2],ne=me[w+12>>2],le=[],D=0;D<32;D++)le.push(ce[w+D+17]);return _.tty.ops.ioctl_tcsets(_.tty,a,{c_iflag:L,c_oflag:z,c_cflag:J,c_lflag:ne,c_cc:le})}return 0}case 21519:{if(!_.tty)return-59;var w=mi();return me[w>>2]=0,0}case 21520:return _.tty?-28:-59;case 21531:{var w=mi();return I.ioctl(_,a,w)}case 21523:{if(!_.tty)return-59;if(_.tty.ops.ioctl_tiocgwinsz){var de=_.tty.ops.ioctl_tiocgwinsz(_.tty),w=mi();De[w>>1]=de[0],De[w+2>>1]=de[1]}return 0}case 21524:return _.tty?0:-59;case 21515:return _.tty?0:-59;default:return-28}}catch(fe){if(typeof I>"u"||fe.name!=="ErrnoError")throw fe;return-fe.errno}}function Ym(s,a){try{return s=_t.getStr(s),_t.writeStat(a,I.lstat(s))}catch(f){if(typeof I>"u"||f.name!=="ErrnoError")throw f;return-f.errno}}function Zm(s,a,f,_){try{a=_t.getStr(a);var S=_&256,w=_&4096;return _=_&-6401,F(!_,`unknown flags in __syscall_newfstatat: ${_}`),a=_t.calculateAt(s,a,w),_t.writeStat(f,S?I.lstat(a):I.stat(a))}catch(D){if(typeof I>"u"||D.name!=="ErrnoError")throw D;return-D.errno}}function Jm(s,a,f,_){_t.varargs=_;try{a=_t.getStr(a),a=_t.calculateAt(s,a);var S=_?Wt():0;return I.open(a,f,S).fd}catch(w){if(typeof I>"u"||w.name!=="ErrnoError")throw w;return-w.errno}}function jm(s,a){try{return s=_t.getStr(s),_t.writeStat(a,I.stat(s))}catch(f){if(typeof I>"u"||f.name!=="ErrnoError")throw f;return-f.errno}}var Km=()=>oe("native code called abort()"),Xt=s=>{for(var a="";;){var f=be[s++];if(!f)return a;a+=String.fromCharCode(f)}},is={},Cr={},sa={},js=class extends Error{constructor(a){super(a),this.name="BindingError"}},yt=s=>{throw new js(s)};function Qm(s,a,f={}){var _=a.name;if(s||yt(`type "${_}" must have a positive integer typeid pointer`),Cr.hasOwnProperty(s)){if(f.ignoreDuplicateRegistrations)return;yt(`Cannot register type '${_}' twice`)}if(Cr[s]=a,delete sa[s],is.hasOwnProperty(s)){var S=is[s];delete is[s],S.forEach(w=>w())}}function Wn(s,a,f={}){if(a.argPackAdvance===void 0)throw new TypeError("registerType registeredInstance requires argPackAdvance");return Qm(s,a,f)}var hf=(s,a,f)=>{switch(a){case 1:return f?_=>ce[_]:_=>be[_];case 2:return f?_=>De[_>>1]:_=>Ce[_>>1];case 4:return f?_=>me[_>>2]:_=>Pe[_>>2];case 8:return f?_=>Ge[_>>3]:_=>je[_>>3];default:throw new TypeError(`invalid integer width (${a}): ${s}`)}},Rr=s=>{if(s===null)return"null";var a=typeof s;return a==="object"||a==="array"||a==="function"?s.toString():""+s},uf=(s,a,f,_)=>{if(a<f||a>_)throw new TypeError(`Passing a number "${Rr(a)}" from JS side to C/C++ side to an argument of type "${s}", which is outside the valid range [${f}, ${_}]!`)},eg=(s,a,f,_,S)=>{a=Xt(a);let w=_===0n,D=L=>L;if(w){let L=f*8;D=z=>BigInt.asUintN(L,z),S=D(S)}Wn(s,{name:a,fromWireType:D,toWireType:(L,z)=>{if(typeof z=="number")z=BigInt(z);else if(typeof z!="bigint")throw new TypeError(`Cannot convert "${Rr(z)}" to ${this.name}`);return uf(a,z,_,S),z},argPackAdvance:gi,readValueFromPointer:hf(a,f,!w),destructorFunction:null})},gi=8,tg=(s,a,f,_)=>{a=Xt(a),Wn(s,{name:a,fromWireType:function(S){return!!S},toWireType:function(S,w){return w?f:_},argPackAdvance:gi,readValueFromPointer:function(S){return this.fromWireType(be[S])},destructorFunction:null})},ng=s=>({count:s.count,deleteScheduled:s.deleteScheduled,preservePointerOnDelete:s.preservePointerOnDelete,ptr:s.ptr,ptrType:s.ptrType,smartPtr:s.smartPtr,smartPtrType:s.smartPtrType}),zl=s=>{function a(f){return f.$$.ptrType.registeredClass.name}yt(a(s)+" instance already deleted")},Vl=!1,ff=s=>{},ig=s=>{s.smartPtr?s.smartPtrType.rawDestructor(s.smartPtr):s.ptrType.registeredClass.rawDestructor(s.ptr)},df=s=>{s.count.value-=1;var a=s.count.value===0;a&&ig(s)},pf=(s,a,f)=>{if(a===f)return s;if(f.baseClass===void 0)return null;var _=pf(s,a,f.baseClass);return _===null?null:f.downcast(_)},mf={},rg={},sg=(s,a)=>{for(a===void 0&&yt("ptr should not be undefined");s.baseClass;)a=s.upcast(a),s=s.baseClass;return a},og=(s,a)=>(a=sg(s,a),rg[a]),ag=class extends Error{constructor(a){super(a),this.name="InternalError"}},oa=s=>{throw new ag(s)},aa=(s,a)=>{(!a.ptrType||!a.ptr)&&oa("makeClassHandle requires ptr and ptrType");var f=!!a.smartPtrType,_=!!a.smartPtr;return f!==_&&oa("Both smartPtrType and smartPtr must be specified"),a.count={value:1},Ks(Object.create(s,{$$:{value:a,writable:!0}}))};function gf(s){var a=this.getPointee(s);if(!a)return this.destructor(s),null;var f=og(this.registeredClass,a);if(f!==void 0){if(f.$$.count.value===0)return f.$$.ptr=a,f.$$.smartPtr=s,f.clone();var _=f.clone();return this.destructor(s),_}function S(){return this.isSmartPointer?aa(this.registeredClass.instancePrototype,{ptrType:this.pointeeType,ptr:a,smartPtrType:this,smartPtr:s}):aa(this.registeredClass.instancePrototype,{ptrType:this,ptr:s})}var w=this.registeredClass.getActualType(a),D=mf[w];if(!D)return S.call(this);var L;this.isConst?L=D.constPointerType:L=D.pointerType;var z=pf(a,this.registeredClass,L.registeredClass);return z===null?S.call(this):this.isSmartPointer?aa(L.registeredClass.instancePrototype,{ptrType:L,ptr:z,smartPtrType:this,smartPtr:s}):aa(L.registeredClass.instancePrototype,{ptrType:L,ptr:z})}var Ks=s=>typeof FinalizationRegistry>"u"?(Ks=a=>a,s):(Vl=new FinalizationRegistry(a=>{console.warn(a.leakWarning),df(a.$$)}),Ks=a=>{var f=a.$$,_=!!f.smartPtr;if(_){var S={$$:f},w=f.ptrType.registeredClass,D=new Error(`Embind found a leaked C++ instance ${w.name} <${Ve(f.ptr)}>.
We'll free it automatically in this case, but this functionality is not reliable across various environments.
Make sure to invoke .delete() manually once you're done with the instance instead.
Originally allocated`);"captureStackTrace"in Error&&Error.captureStackTrace(D,gf),S.leakWarning=D.stack.replace(/^Error: /,""),Vl.register(a,S,a)}return a},ff=a=>Vl.unregister(a),Ks(s)),ca=[],cg=()=>{for(;ca.length;){var s=ca.pop();s.$$.deleteScheduled=!1,s.delete()}},_f,lg=()=>{let s=la.prototype;Object.assign(s,{isAliasOf(f){if(!(this instanceof la)||!(f instanceof la))return!1;var _=this.$$.ptrType.registeredClass,S=this.$$.ptr;f.$$=f.$$;for(var w=f.$$.ptrType.registeredClass,D=f.$$.ptr;_.baseClass;)S=_.upcast(S),_=_.baseClass;for(;w.baseClass;)D=w.upcast(D),w=w.baseClass;return _===w&&S===D},clone(){if(this.$$.ptr||zl(this),this.$$.preservePointerOnDelete)return this.$$.count.value+=1,this;var f=Ks(Object.create(Object.getPrototypeOf(this),{$$:{value:ng(this.$$)}}));return f.$$.count.value+=1,f.$$.deleteScheduled=!1,f},delete(){this.$$.ptr||zl(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&yt("Object already scheduled for deletion"),ff(this),df(this.$$),this.$$.preservePointerOnDelete||(this.$$.smartPtr=void 0,this.$$.ptr=void 0)},isDeleted(){return!this.$$.ptr},deleteLater(){return this.$$.ptr||zl(this),this.$$.deleteScheduled&&!this.$$.preservePointerOnDelete&&yt("Object already scheduled for deletion"),ca.push(this),ca.length===1&&_f&&_f(cg),this.$$.deleteScheduled=!0,this}});let a=Symbol.dispose;a&&(s[a]=s.delete)};function la(){}var ha=(s,a)=>Object.defineProperty(a,"name",{value:s}),Hl=(s,a,f)=>{if(s[a].overloadTable===void 0){var _=s[a];s[a]=function(...S){return s[a].overloadTable.hasOwnProperty(S.length)||yt(`Function '${f}' called with an invalid number of arguments (${S.length}) - expects one of (${s[a].overloadTable})!`),s[a].overloadTable[S.length].apply(this,S)},s[a].overloadTable=[],s[a].overloadTable[_.argCount]=_}},Gl=(s,a,f)=>{t.hasOwnProperty(s)?((f===void 0||t[s].overloadTable!==void 0&&t[s].overloadTable[f]!==void 0)&&yt(`Cannot register public name '${s}' twice`),Hl(t,s,s),t[s].overloadTable.hasOwnProperty(f)&&yt(`Cannot register multiple overloads of a function with the same number of arguments (${f})!`),t[s].overloadTable[f]=a):(t[s]=a,t[s].argCount=f)},hg=48,ug=57,fg=s=>{F(typeof s=="string"),s=s.replace(/[^a-zA-Z0-9_]/g,"$");var a=s.charCodeAt(0);return a>=hg&&a<=ug?`_${s}`:s};function dg(s,a,f,_,S,w,D,L){this.name=s,this.constructor=a,this.instancePrototype=f,this.rawDestructor=_,this.baseClass=S,this.getActualType=w,this.upcast=D,this.downcast=L,this.pureVirtualFunctions=[]}var ua=(s,a,f)=>{for(;a!==f;)a.upcast||yt(`Expected null or instance of ${f.name}, got an instance of ${a.name}`),s=a.upcast(s),a=a.baseClass;return s};function pg(s,a){if(a===null)return this.isReference&&yt(`null is not a valid ${this.name}`),0;a.$$||yt(`Cannot pass "${Rr(a)}" as a ${this.name}`),a.$$.ptr||yt(`Cannot pass deleted object as a pointer of type ${this.name}`);var f=a.$$.ptrType.registeredClass,_=ua(a.$$.ptr,f,this.registeredClass);return _}function mg(s,a){var f;if(a===null)return this.isReference&&yt(`null is not a valid ${this.name}`),this.isSmartPointer?(f=this.rawConstructor(),s!==null&&s.push(this.rawDestructor,f),f):0;(!a||!a.$$)&&yt(`Cannot pass "${Rr(a)}" as a ${this.name}`),a.$$.ptr||yt(`Cannot pass deleted object as a pointer of type ${this.name}`),!this.isConst&&a.$$.ptrType.isConst&&yt(`Cannot convert argument of type ${a.$$.smartPtrType?a.$$.smartPtrType.name:a.$$.ptrType.name} to parameter type ${this.name}`);var _=a.$$.ptrType.registeredClass;if(f=ua(a.$$.ptr,_,this.registeredClass),this.isSmartPointer)switch(a.$$.smartPtr===void 0&&yt("Passing raw pointer to smart pointer is illegal"),this.sharingPolicy){case 0:a.$$.smartPtrType===this?f=a.$$.smartPtr:yt(`Cannot convert argument of type ${a.$$.smartPtrType?a.$$.smartPtrType.name:a.$$.ptrType.name} to parameter type ${this.name}`);break;case 1:f=a.$$.smartPtr;break;case 2:if(a.$$.smartPtrType===this)f=a.$$.smartPtr;else{var S=a.clone();f=this.rawShare(f,Ht.toHandle(()=>S.delete())),s!==null&&s.push(this.rawDestructor,f)}break;default:yt("Unsupporting sharing policy")}return f}function gg(s,a){if(a===null)return this.isReference&&yt(`null is not a valid ${this.name}`),0;a.$$||yt(`Cannot pass "${Rr(a)}" as a ${this.name}`),a.$$.ptr||yt(`Cannot pass deleted object as a pointer of type ${this.name}`),a.$$.ptrType.isConst&&yt(`Cannot convert argument of type ${a.$$.ptrType.name} to parameter type ${this.name}`);var f=a.$$.ptrType.registeredClass,_=ua(a.$$.ptr,f,this.registeredClass);return _}function fa(s){return this.fromWireType(Pe[s>>2])}var _g=()=>{Object.assign(da.prototype,{getPointee(s){return this.rawGetPointee&&(s=this.rawGetPointee(s)),s},destructor(s){this.rawDestructor?.(s)},argPackAdvance:gi,readValueFromPointer:fa,fromWireType:gf})};function da(s,a,f,_,S,w,D,L,z,J,ne){this.name=s,this.registeredClass=a,this.isReference=f,this.isConst=_,this.isSmartPointer=S,this.pointeeType=w,this.sharingPolicy=D,this.rawGetPointee=L,this.rawConstructor=z,this.rawShare=J,this.rawDestructor=ne,!S&&a.baseClass===void 0?_?(this.toWireType=pg,this.destructorFunction=null):(this.toWireType=gg,this.destructorFunction=null):this.toWireType=mg}var vf=(s,a,f)=>{t.hasOwnProperty(s)||oa("Replacing nonexistent public symbol"),t[s].overloadTable!==void 0&&f!==void 0?t[s].overloadTable[f]=a:(t[s]=a,t[s].argCount=f)},yf=[],pa,Se=s=>{var a=yf[s];return a||(yf[s]=a=pa.get(s)),F(pa.get(s)==a,"JavaScript-side Wasm function table mirror is out of date!"),a},_i=(s,a,f=!1)=>{F(!f,"Async bindings are only supported with JSPI."),s=Xt(s);function _(){var w=Se(a);return w}var S=_();return typeof S!="function"&&yt(`unknown function pointer with signature ${s}: ${a}`),S};class vg extends Error{}var xf=s=>{var a=kf(s),f=Xt(a);return Kn(a),f},Pr=(s,a)=>{var f=[],_={};function S(w){if(!_[w]&&!Cr[w]){if(sa[w]){sa[w].forEach(S);return}f.push(w),_[w]=!0}}throw a.forEach(S),new vg(`${s}: `+f.map(xf).join([", "]))},jn=(s,a,f)=>{s.forEach(L=>sa[L]=a);function _(L){var z=f(L);z.length!==s.length&&oa("Mismatched type converter count");for(var J=0;J<s.length;++J)Wn(s[J],z[J])}var S=new Array(a.length),w=[],D=0;a.forEach((L,z)=>{Cr.hasOwnProperty(L)?S[z]=Cr[L]:(w.push(L),is.hasOwnProperty(L)||(is[L]=[]),is[L].push(()=>{S[z]=Cr[L],++D,D===w.length&&_(S)}))}),w.length===0&&_(S)},yg=(s,a,f,_,S,w,D,L,z,J,ne,le,de)=>{ne=Xt(ne),w=_i(S,w),L&&=_i(D,L),J&&=_i(z,J),de=_i(le,de);var fe=fg(ne);Gl(fe,function(){Pr(`Cannot construct ${ne} due to unbound types`,[_])}),jn([s,a,f],_?[_]:[],ve=>{ve=ve[0];var Qe,vt;_?(Qe=ve.registeredClass,vt=Qe.instancePrototype):vt=la.prototype;var mt=ha(ne,function(...Nt){if(Object.getPrototypeOf(this)!==Bt)throw new js(`Use 'new' to construct ${ne}`);if(wt.constructor_body===void 0)throw new js(`${ne} has no accessible constructor`);var to=wt.constructor_body[Nt.length];if(to===void 0)throw new js(`Tried to invoke ctor of ${ne} with invalid number of parameters (${Nt.length}) - expected (${Object.keys(wt.constructor_body).toString()}) parameters instead!`);return to.apply(this,Nt)}),Bt=Object.create(vt,{constructor:{value:mt}});mt.prototype=Bt;var wt=new dg(ne,mt,Bt,de,Qe,w,L,J);wt.baseClass&&(wt.baseClass.__derivedClasses??=[],wt.baseClass.__derivedClasses.push(wt));var Mn=new da(ne,wt,!0,!1,!1),tn=new da(ne+"*",wt,!1,!1,!1),Dn=new da(ne+" const*",wt,!1,!0,!1);return mf[s]={pointerType:tn,constPointerType:Dn},vf(fe,mt),[Mn,tn,Dn]})},Wl=s=>{for(;s.length;){var a=s.pop(),f=s.pop();f(a)}};function Sf(s){for(var a=1;a<s.length;++a)if(s[a]!==null&&s[a].destructorFunction===void 0)return!0;return!1}function xg(s,a,f,_,S){if(s<a||s>f){var w=a==f?a:`${a} to ${f}`;S(`function ${_} called with ${s} arguments, expected ${w}`)}}function Sg(s,a,f,_){var S=Sf(s),w=s.length-2,D=[],L=["fn"];a&&L.push("thisWired");for(var z=0;z<w;++z)D.push(`arg${z}`),L.push(`arg${z}Wired`);D=D.join(","),L=L.join(",");var J=`return function (${D}) {
`;J+=`checkArgCount(arguments.length, minArgs, maxArgs, humanName, throwBindingError);
`,S&&(J+=`var destructors = [];
`);var ne=S?"destructors":"null",le=["humanName","throwBindingError","invoker","fn","runDestructors","retType","classParam"];a&&(J+=`var thisWired = classParam['toWireType'](${ne}, this);
`);for(var z=0;z<w;++z)J+=`var arg${z}Wired = argType${z}['toWireType'](${ne}, arg${z});
`,le.push(`argType${z}`);if(J+=(f||_?"var rv = ":"")+`invoker(${L});
`,S)J+=`runDestructors(destructors);
`;else for(var z=a?1:2;z<s.length;++z){var de=z===1?"thisWired":"arg"+(z-2)+"Wired";s[z].destructorFunction!==null&&(J+=`${de}_dtor(${de});
`,le.push(`${de}_dtor`))}return f&&(J+=`var ret = retType['fromWireType'](rv);
return ret;
`),J+=`}
`,le.push("checkArgCount","minArgs","maxArgs"),J=`if (arguments.length !== ${le.length}){ throw new Error(humanName + "Expected ${le.length} closure arguments " + arguments.length + " given."); }
${J}`,[le,J]}function bg(s){for(var a=s.length-2,f=s.length-1;f>=2&&s[f].optional;--f)a--;return a}function ma(s,a,f,_,S,w){var D=a.length;D<2&&yt("argTypes array size mismatch! Must at least get return value and 'this' types!"),F(!w,"Async bindings are only supported with JSPI.");for(var L=a[1]!==null&&f!==null,z=Sf(a),J=a[0].name!=="void",ne=D-2,le=bg(a),de=[s,yt,_,S,Wl,a[0],a[1]],fe=0;fe<D-2;++fe)de.push(a[fe+2]);if(!z)for(var fe=L?1:2;fe<a.length;++fe)a[fe].destructorFunction!==null&&de.push(a[fe].destructorFunction);de.push(xg,le,ne);let[ve,Qe]=Sg(a,L,J,w);var vt=new Function(...ve,Qe)(...de);return ha(s,vt)}var ga=(s,a)=>{for(var f=[],_=0;_<s;_++)f.push(Pe[a+_*4>>2]);return f},Xl=s=>{s=s.trim();let a=s.indexOf("(");return a===-1?s:(F(s.endsWith(")"),"Parentheses for argument names should match."),s.slice(0,a))},Mg=(s,a,f,_,S,w,D,L,z)=>{var J=ga(f,_);a=Xt(a),a=Xl(a),w=_i(S,w,L),jn([],[s],ne=>{ne=ne[0];var le=`${ne.name}.${a}`;function de(){Pr(`Cannot call ${le} due to unbound types`,J)}a.startsWith("@@")&&(a=Symbol[a.substring(2)]);var fe=ne.registeredClass.constructor;return fe[a]===void 0?(de.argCount=f-1,fe[a]=de):(Hl(fe,a,le),fe[a].overloadTable[f-1]=de),jn([],J,ve=>{var Qe=[ve[0],null].concat(ve.slice(1)),vt=ma(le,Qe,null,w,D,L);if(fe[a].overloadTable===void 0?(vt.argCount=f-1,fe[a]=vt):fe[a].overloadTable[f-1]=vt,ne.registeredClass.__derivedClasses)for(let mt of ne.registeredClass.__derivedClasses)mt.constructor.hasOwnProperty(a)||(mt.constructor[a]=vt);return[]}),[]})},wg=(s,a,f,_,S,w)=>{F(a>0);var D=ga(a,f);S=_i(_,S),jn([],[s],L=>{L=L[0];var z=`constructor ${L.name}`;if(L.registeredClass.constructor_body===void 0&&(L.registeredClass.constructor_body=[]),L.registeredClass.constructor_body[a-1]!==void 0)throw new js(`Cannot register multiple constructors with identical number of parameters (${a-1}) for class '${L.name}'! Overload resolution is currently only performed using the parameter count, not actual type info!`);return L.registeredClass.constructor_body[a-1]=()=>{Pr(`Cannot construct ${L.name} due to unbound types`,D)},jn([],D,J=>(J.splice(1,0,null),L.registeredClass.constructor_body[a-1]=ma(z,J,null,S,w),[])),[]})},Eg=(s,a,f,_,S,w,D,L,z,J)=>{var ne=ga(f,_);a=Xt(a),a=Xl(a),w=_i(S,w,z),jn([],[s],le=>{le=le[0];var de=`${le.name}.${a}`;a.startsWith("@@")&&(a=Symbol[a.substring(2)]),L&&le.registeredClass.pureVirtualFunctions.push(a);function fe(){Pr(`Cannot call ${de} due to unbound types`,ne)}var ve=le.registeredClass.instancePrototype,Qe=ve[a];return Qe===void 0||Qe.overloadTable===void 0&&Qe.className!==le.name&&Qe.argCount===f-2?(fe.argCount=f-2,fe.className=le.name,ve[a]=fe):(Hl(ve,a,de),ve[a].overloadTable[f-2]=fe),jn([],ne,vt=>{var mt=ma(de,vt,le,w,D,z);return ve[a].overloadTable===void 0?(mt.argCount=f-2,ve[a]=mt):ve[a].overloadTable[f-2]=mt,[]}),[]})},bf=(s,a,f)=>(s instanceof Object||yt(`${f} with invalid "this": ${s}`),s instanceof a.registeredClass.constructor||yt(`${f} incompatible with "this" of type ${s.constructor.name}`),s.$$.ptr||yt(`cannot call emscripten binding method ${f} on deleted object`),ua(s.$$.ptr,s.$$.ptrType.registeredClass,a.registeredClass)),Tg=(s,a,f,_,S,w,D,L,z,J)=>{a=Xt(a),S=_i(_,S),jn([],[s],ne=>{ne=ne[0];var le=`${ne.name}.${a}`,de={get(){Pr(`Cannot access ${le} due to unbound types`,[f,D])},enumerable:!0,configurable:!0};return z?de.set=()=>Pr(`Cannot access ${le} due to unbound types`,[f,D]):de.set=fe=>yt(le+" is a read-only property"),Object.defineProperty(ne.registeredClass.instancePrototype,a,de),jn([],z?[f,D]:[f],fe=>{var ve=fe[0],Qe={get(){var mt=bf(this,ne,le+" getter");return ve.fromWireType(S(w,mt))},enumerable:!0};if(z){z=_i(L,z);var vt=fe[1];Qe.set=function(mt){var Bt=bf(this,ne,le+" setter"),wt=[];z(J,Bt,vt.toWireType(wt,mt)),Wl(wt)}}return Object.defineProperty(ne.registeredClass.instancePrototype,a,Qe),[]}),[]})},Ag=(s,a,f)=>{s=Xt(s),jn([],[a],_=>(_=_[0],t[s]=_.fromWireType(f),[]))},Mf=[],vi=[0,1,,1,null,1,!0,1,!1,1],ql=s=>{s>9&&--vi[s+1]===0&&(F(vi[s]!==void 0,"Decref for unallocated handle."),vi[s]=void 0,Mf.push(s))},Ht={toValue:s=>(s||yt(`Cannot use deleted val. handle = ${s}`),F(s===2||vi[s]!==void 0&&s%2===0,`invalid handle: ${s}`),vi[s]),toHandle:s=>{switch(s){case void 0:return 2;case null:return 4;case!0:return 6;case!1:return 8;default:{let a=Mf.pop()||vi.length;return vi[a]=s,vi[a+1]=1,a}}}},wf={name:"emscripten::val",fromWireType:s=>{var a=Ht.toValue(s);return ql(s),a},toWireType:(s,a)=>Ht.toHandle(a),argPackAdvance:gi,readValueFromPointer:fa,destructorFunction:null},Ef=s=>Wn(s,wf),Cg=(s,a,f)=>{switch(a){case 1:return f?function(_){return this.fromWireType(ce[_])}:function(_){return this.fromWireType(be[_])};case 2:return f?function(_){return this.fromWireType(De[_>>1])}:function(_){return this.fromWireType(Ce[_>>1])};case 4:return f?function(_){return this.fromWireType(me[_>>2])}:function(_){return this.fromWireType(Pe[_>>2])};default:throw new TypeError(`invalid integer width (${a}): ${s}`)}},Rg=(s,a,f,_)=>{a=Xt(a);function S(){}S.values={},Wn(s,{name:a,constructor:S,fromWireType:function(w){return this.constructor.values[w]},toWireType:(w,D)=>D.value,argPackAdvance:gi,readValueFromPointer:Cg(a,f,_),destructorFunction:null}),Gl(a,S)},Qs=(s,a)=>{var f=Cr[s];return f===void 0&&yt(`${a} has unknown type ${xf(s)}`),f},Pg=(s,a,f)=>{var _=Qs(s,"enum");a=Xt(a);var S=_.constructor,w=Object.create(_.constructor.prototype,{value:{value:f},constructor:{value:ha(`${_.name}_${a}`,function(){})}});S.values[f]=w,S[a]=w},Ig=(s,a)=>{switch(a){case 4:return function(f){return this.fromWireType(W[f>>2])};case 8:return function(f){return this.fromWireType(at[f>>3])};default:throw new TypeError(`invalid float width (${a}): ${s}`)}},Dg=(s,a,f)=>{a=Xt(a),Wn(s,{name:a,fromWireType:_=>_,toWireType:(_,S)=>{if(typeof S!="number"&&typeof S!="boolean")throw new TypeError(`Cannot convert ${Rr(S)} to ${this.name}`);return S},argPackAdvance:gi,readValueFromPointer:Ig(a,f),destructorFunction:null})},Fg=(s,a,f,_,S,w,D,L)=>{var z=ga(a,f);s=Xt(s),s=Xl(s),S=_i(_,S,D),Gl(s,function(){Pr(`Cannot call ${s} due to unbound types`,z)},a-1),jn([],z,J=>{var ne=[J[0],null].concat(J.slice(1));return vf(s,ma(s,ne,null,S,w,D),a-1),[]})},Lg=(s,a,f,_,S)=>{a=Xt(a);let w=_===0,D=z=>z;if(w){var L=32-8*f;D=z=>z<<L>>>L,S=D(S)}Wn(s,{name:a,fromWireType:D,toWireType:(z,J)=>{if(typeof J!="number"&&typeof J!="boolean")throw new TypeError(`Cannot convert "${Rr(J)}" to ${a}`);return uf(a,J,_,S),J},argPackAdvance:gi,readValueFromPointer:hf(a,f,_!==0),destructorFunction:null})},Ug=(s,a,f)=>{var _=[Int8Array,Uint8Array,Int16Array,Uint16Array,Int32Array,Uint32Array,Float32Array,Float64Array,BigInt64Array,BigUint64Array],S=_[a];function w(D){var L=Pe[D>>2],z=Pe[D+4>>2];return new S(ce.buffer,z,L)}f=Xt(f),Wn(s,{name:f,fromWireType:w,argPackAdvance:gi,readValueFromPointer:w},{ignoreDuplicateRegistrations:!0})},Ng=Object.assign({optional:!0},wf),Og=(s,a)=>{Wn(s,Ng)},Ir=(s,a,f)=>(F(typeof f=="number","stringToUTF8(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),nt(s,be,a,f)),kg=(s,a)=>{a=Xt(a);var f=!0;Wn(s,{name:a,fromWireType(_){var S=Pe[_>>2],w=_+4,D;if(f)for(var L=w,z=0;z<=S;++z){var J=w+z;if(z==S||be[J]==0){var ne=J-L,le=Hn(L,ne);D===void 0?D=le:(D+="\0",D+=le),L=J+1}}else{for(var de=new Array(S),z=0;z<S;++z)de[z]=String.fromCharCode(be[w+z]);D=de.join("")}return Kn(_),D},toWireType(_,S){S instanceof ArrayBuffer&&(S=new Uint8Array(S));var w,D=typeof S=="string";D||ArrayBuffer.isView(S)&&S.BYTES_PER_ELEMENT==1||yt("Cannot pass non-string to std::string"),f&&D?w=Oe(S):w=S.length;var L=Jl(4+w+1),z=L+4;if(Pe[L>>2]=w,D)if(f)Ir(S,z,w+1);else for(var J=0;J<w;++J){var ne=S.charCodeAt(J);ne>255&&(Kn(L),yt("String has UTF-16 code units that do not fit in 8 bits")),be[z+J]=ne}else be.set(S,z);return _!==null&&_.push(Kn,L),L},argPackAdvance:gi,readValueFromPointer:fa,destructorFunction(_){Kn(_)}})},Tf=typeof TextDecoder<"u"?new TextDecoder("utf-16le"):void 0,Bg=(s,a)=>{F(s%2==0,"Pointer passed to UTF16ToString must be aligned to two bytes!");for(var f=s>>1,_=f+a/2,S=f;!(S>=_)&&Ce[S];)++S;if(S-f>16&&Tf)return Tf.decode(Ce.subarray(f,S));for(var w="",D=f;!(D>=_);++D){var L=Ce[D];if(L==0)break;w+=String.fromCharCode(L)}return w},zg=(s,a,f)=>{if(F(a%2==0,"Pointer passed to stringToUTF16 must be aligned to two bytes!"),F(typeof f=="number","stringToUTF16(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),f??=2147483647,f<2)return 0;f-=2;for(var _=a,S=f<s.length*2?f/2:s.length,w=0;w<S;++w){var D=s.charCodeAt(w);De[a>>1]=D,a+=2}return De[a>>1]=0,a-_},Vg=s=>s.length*2,Hg=(s,a)=>{F(s%4==0,"Pointer passed to UTF32ToString must be aligned to four bytes!");for(var f="",_=0;!(_>=a/4);_++){var S=me[s+_*4>>2];if(!S)break;f+=String.fromCodePoint(S)}return f},Gg=(s,a,f)=>{if(F(a%4==0,"Pointer passed to stringToUTF32 must be aligned to four bytes!"),F(typeof f=="number","stringToUTF32(str, outPtr, maxBytesToWrite) is missing the third parameter that specifies the length of the output buffer!"),f??=2147483647,f<4)return 0;for(var _=a,S=_+f-4,w=0;w<s.length;++w){var D=s.codePointAt(w);if(D>65535&&w++,me[a>>2]=D,a+=4,a+4>S)break}return me[a>>2]=0,a-_},Wg=s=>{for(var a=0,f=0;f<s.length;++f){var _=s.codePointAt(f);_>65535&&f++,a+=4}return a},Xg=(s,a,f)=>{f=Xt(f);var _,S,w,D;a===2?(_=Bg,S=zg,D=Vg,w=L=>Ce[L>>1]):a===4&&(_=Hg,S=Gg,D=Wg,w=L=>Pe[L>>2]),Wn(s,{name:f,fromWireType:L=>{for(var z=Pe[L>>2],J,ne=L+4,le=0;le<=z;++le){var de=L+4+le*a;if(le==z||w(de)==0){var fe=de-ne,ve=_(ne,fe);J===void 0?J=ve:(J+="\0",J+=ve),ne=de+a}}return Kn(L),J},toWireType:(L,z)=>{typeof z!="string"&&yt(`Cannot pass non-string to C++ string type ${f}`);var J=D(z),ne=Jl(4+J+a);return Pe[ne>>2]=J/a,S(z,ne+4,J+a),L!==null&&L.push(Kn,ne),ne},argPackAdvance:gi,readValueFromPointer:fa,destructorFunction(L){Kn(L)}})},qg=(s,a)=>{Ef(s)},$g=(s,a)=>{a=Xt(a),Wn(s,{isVoid:!0,name:a,argPackAdvance:0,fromWireType:()=>{},toWireType:(f,_)=>{}})},Yg=()=>{throw new G},Af=(s,a,f)=>{var _=[],S=s.toWireType(_,f);return _.length&&(Pe[a>>2]=Ht.toHandle(_)),S},Zg=(s,a,f)=>(s=Ht.toValue(s),a=Qs(a,"emval::as"),Af(a,f,s)),Jg=(s,a)=>(s=Ht.toValue(s),a=Qs(a,"emval::as"),a.toWireType(null,s)),_a=[],jg=(s,a,f,_)=>(s=_a[s],a=Ht.toValue(a),s(null,a,f,_)),Kg={},$l=s=>{var a=Kg[s];return a===void 0?Xt(s):a},Qg=(s,a,f,_,S)=>(s=_a[s],a=Ht.toValue(a),f=$l(f),s(a,a[f],_,S)),Cf=()=>globalThis,e0=s=>s===0?Ht.toHandle(Cf()):(s=$l(s),Ht.toHandle(Cf()[s])),t0=s=>{var a=_a.length;return _a.push(s),a},n0=(s,a)=>{for(var f=new Array(s),_=0;_<s;++_)f[_]=Qs(Pe[a+_*4>>2],`parameter ${_}`);return f},i0=(s,a,f)=>{var _=n0(s,a),S=_.shift();s--;var w=`return function (obj, func, destructorsRef, args) {
`,D=0,L=[];f===0&&L.push("obj");for(var z=["retType"],J=[S],ne=0;ne<s;++ne)L.push(`arg${ne}`),z.push(`argType${ne}`),J.push(_[ne]),w+=`  var arg${ne} = argType${ne}.readValueFromPointer(args${D?"+"+D:""});
`,D+=_[ne].argPackAdvance;var le=f===1?"new func":"func.call";w+=`  var rv = ${le}(${L.join(", ")});
`,S.isVoid||(z.push("emval_returnValue"),J.push(Af),w+=`  return emval_returnValue(retType, destructorsRef, rv);
`),w+=`};
`;var de=new Function(...z,w)(...J),fe=`methodCaller<(${_.map(ve=>ve.name).join(", ")}) => ${S.name}>`;return t0(ha(fe,de))},r0=(s,a)=>(s=Ht.toValue(s),a=Ht.toValue(a),Ht.toHandle(s[a])),s0=s=>{s>9&&(vi[s+1]+=1)},o0=s=>(s=Ht.toValue(s),typeof s=="number"),a0=s=>(s=Ht.toValue(s),typeof s=="string"),c0=()=>Ht.toHandle([]),l0=s=>Ht.toHandle($l(s)),h0=s=>{var a=Ht.toValue(s);Wl(a),ql(s)},u0=(s,a)=>{s=Qs(s,"_emval_take_value");var f=s.readValueFromPointer(a);return Ht.toHandle(f)},f0=s=>{throw s=Ht.toValue(s),s},d0=s=>s%4===0&&(s%100!==0||s%400===0),p0=[0,31,60,91,121,152,182,213,244,274,305,335],m0=[0,31,59,90,120,151,181,212,243,273,304,334],Rf=s=>{var a=d0(s.getFullYear()),f=a?p0:m0,_=f[s.getMonth()]+s.getDate()-1;return _},g0=9007199254740992,_0=-9007199254740992,Yl=s=>s<_0||s>g0?NaN:Number(s);function v0(s,a){s=Yl(s);var f=new Date(s*1e3);me[a>>2]=f.getSeconds(),me[a+4>>2]=f.getMinutes(),me[a+8>>2]=f.getHours(),me[a+12>>2]=f.getDate(),me[a+16>>2]=f.getMonth(),me[a+20>>2]=f.getFullYear()-1900,me[a+24>>2]=f.getDay();var _=Rf(f)|0;me[a+28>>2]=_,me[a+36>>2]=-(f.getTimezoneOffset()*60);var S=new Date(f.getFullYear(),0,1),w=new Date(f.getFullYear(),6,1).getTimezoneOffset(),D=S.getTimezoneOffset(),L=(w!=D&&f.getTimezoneOffset()==Math.min(D,w))|0;me[a+32>>2]=L}var y0=function(s){var a=(()=>{var f=new Date(me[s+20>>2]+1900,me[s+16>>2],me[s+12>>2],me[s+8>>2],me[s+4>>2],me[s>>2],0),_=me[s+32>>2],S=f.getTimezoneOffset(),w=new Date(f.getFullYear(),0,1),D=new Date(f.getFullYear(),6,1).getTimezoneOffset(),L=w.getTimezoneOffset(),z=Math.min(L,D);if(_<0)me[s+32>>2]=+(D!=L&&z==S);else if(_>0!=(z==S)){var J=Math.max(L,D),ne=_>0?z:J;f.setTime(f.getTime()+(ne-S)*6e4)}me[s+24>>2]=f.getDay();var le=Rf(f)|0;me[s+28>>2]=le,me[s>>2]=f.getSeconds(),me[s+4>>2]=f.getMinutes(),me[s+8>>2]=f.getHours(),me[s+12>>2]=f.getDate(),me[s+16>>2]=f.getMonth(),me[s+20>>2]=f.getYear();var de=f.getTime();return isNaN(de)?-1:de/1e3})();return BigInt(a)},x0=(s,a,f,_)=>{var S=new Date().getFullYear(),w=new Date(S,0,1),D=new Date(S,6,1),L=w.getTimezoneOffset(),z=D.getTimezoneOffset(),J=Math.max(L,z);Pe[s>>2]=J*60,me[a>>2]=+(L!=z);var ne=fe=>{var ve=fe>=0?"-":"+",Qe=Math.abs(fe),vt=String(Math.floor(Qe/60)).padStart(2,"0"),mt=String(Qe%60).padStart(2,"0");return`UTC${ve}${vt}${mt}`},le=ne(L),de=ne(z);F(le),F(de),F(Oe(le)<=16,`timezone name truncated to fit in TZNAME_MAX (${le})`),F(Oe(de)<=16,`timezone name truncated to fit in TZNAME_MAX (${de})`),z<L?(Ir(le,f,17),Ir(de,_,17)):(Ir(le,_,17),Ir(de,f,17))},Pf=()=>performance.now(),If=()=>Date.now(),S0=1,b0=s=>s>=0&&s<=3;function M0(s,a,f){if(a=Yl(a),!b0(s))return 28;var _;if(s===0)_=If();else if(S0)_=Pf();else return 52;var S=Math.round(_*1e3*1e3);return Ge[f>>3]=BigInt(S),0}var va=[],w0=(s,a)=>{F(Array.isArray(va)),F(a%16==0),va.length=0;for(var f;f=be[s++];){var _=String.fromCharCode(f),S=["d","f","i","p"];S.push("j"),F(S.includes(_),`Invalid character ${f}("${_}") in readEmAsmArgs! Use only [${S}], and do not specify "v" for void return argument.`);var w=f!=105;w&=f!=112,a+=w&&a%8?4:0,va.push(f==112?Pe[a>>2]:f==106?Ge[a>>3]:f==105?me[a>>2]:at[a>>3]),a+=w?8:4}return va},E0=(s,a,f)=>{var _=w0(a,f);return F(Of.hasOwnProperty(s),`No EM_ASM constant found at address ${s}.  The loaded WebAssembly file is likely out of sync with the generated JavaScript.`),Of[s](..._)},T0=(s,a,f)=>E0(s,a,f),Df=()=>2147483648,A0=()=>Df(),C0=(s,a)=>(F(a,"alignment argument is required"),Math.ceil(s/a)*a),R0=s=>{var a=he.buffer,f=(s-a.byteLength+65535)/65536|0;try{return he.grow(f),At(),1}catch(_){M(`growMemory: Attempted to grow heap from ${a.byteLength} bytes to ${s} bytes, but got error: ${_}`)}},P0=s=>{var a=be.length;s>>>=0,F(s>a);var f=Df();if(s>f)return M(`Cannot enlarge memory, requested ${s} bytes, but the limit is ${f} bytes!`),!1;for(var _=1;_<=4;_*=2){var S=a*(1+.2/_);S=Math.min(S,s+100663296);var w=Math.min(f,C0(Math.max(s,S),65536)),D=R0(w);if(D)return!0}return M(`Failed to grow the heap from ${a} bytes to ${w} bytes, not enough memory!`),!1},Zl={},I0=()=>h||"./this.program",eo=()=>{if(!eo.strings){var s=(typeof navigator=="object"&&navigator.language||"C").replace("-","_")+".UTF-8",a={USER:"web_user",LOGNAME:"web_user",PATH:"/",PWD:"/",HOME:"/home/web_user",LANG:s,_:I0()};for(var f in Zl)Zl[f]===void 0?delete a[f]:a[f]=Zl[f];var _=[];for(var f in a)_.push(`${f}=${a[f]}`);eo.strings=_}return eo.strings},D0=(s,a)=>{var f=0,_=0;for(var S of eo()){var w=a+f;Pe[s+_>>2]=w,f+=Ir(S,w,1/0)+1,_+=4}return 0},F0=(s,a)=>{var f=eo();Pe[s>>2]=f.length;var _=0;for(var S of f)_+=Oe(S)+1;return Pe[a>>2]=_,0},Ff=0,Lf=()=>_e||Ff>0,L0=s=>{O=s,Lf()||(t.onExit?.(s),C=!0),p(s,new ct(s))},U0=(s,a)=>{if(O=s,Kv(),Lf()&&!a){var f=`program exited (with status: ${s}), but keepRuntimeAlive() is set (counter=${Ff}) due to an async operation, so halting execution but not exiting the runtime or preventing further async execution (you can use emscripten_force_exit, if you want to force a true shutdown)`;et?.(f),M(f)}L0(s)},N0=U0;function O0(s){try{var a=_t.getStreamFromFD(s);return I.close(a),0}catch(f){if(typeof I>"u"||f.name!=="ErrnoError")throw f;return f.errno}}var k0=(s,a,f,_)=>{for(var S=0,w=0;w<f;w++){var D=Pe[a>>2],L=Pe[a+4>>2];a+=8;var z=I.read(s,ce,D,L,_);if(z<0)return-1;if(S+=z,z<L)break;typeof _<"u"&&(_+=z)}return S};function B0(s,a,f,_){try{var S=_t.getStreamFromFD(s),w=k0(S,a,f);return Pe[_>>2]=w,0}catch(D){if(typeof I>"u"||D.name!=="ErrnoError")throw D;return D.errno}}function z0(s,a,f,_){a=Yl(a);try{if(isNaN(a))return 61;var S=_t.getStreamFromFD(s);return I.llseek(S,a,f),Ge[_>>3]=BigInt(S.position),S.getdents&&a===0&&f===0&&(S.getdents=null),0}catch(w){if(typeof I>"u"||w.name!=="ErrnoError")throw w;return w.errno}}var V0=(s,a,f,_)=>{for(var S=0,w=0;w<f;w++){var D=Pe[a>>2],L=Pe[a+4>>2];a+=8;var z=I.write(s,ce,D,L,_);if(z<0)return-1;if(S+=z,z<L)break;typeof _<"u"&&(_+=z)}return S};function H0(s,a,f,_){try{var S=_t.getStreamFromFD(s),w=V0(S,a,f);return Pe[_>>2]=w,0}catch(D){if(typeof I>"u"||D.name!=="ErrnoError")throw D;return D.errno}}var G0=s=>s,W0=s=>{var a=t["_"+s];return F(a,"Cannot call unknown function "+s+", make sure it is exported"),a},X0=(s,a)=>{F(s.length>=0,"writeArrayToMemory array must have a length (should be an array or typed array)"),ce.set(s,a)},ya=s=>Gf(s),q0=s=>{var a=Oe(s)+1,f=ya(a);return Ir(s,f,a),f},Uf=(s,a,f,_,S)=>{var w={string:ve=>{var Qe=0;return ve!=null&&ve!==0&&(Qe=q0(ve)),Qe},array:ve=>{var Qe=ya(ve.length);return X0(ve,Qe),Qe}};function D(ve){return a==="string"?Hn(ve):a==="boolean"?!!ve:ve}var L=W0(s),z=[],J=0;if(F(a!=="array",'Return type should not be "array".'),_)for(var ne=0;ne<_.length;ne++){var le=w[f[ne]];le?(J===0&&(J=ue()),z[ne]=le(_[ne])):z[ne]=_[ne]}var de=L(...z);function fe(ve){return J!==0&&se(J),D(ve)}return de=fe(de),de},$0=(s,a,f,_)=>(...S)=>Uf(s,a,f,S,_),Y0=(...s)=>I.createPath(...s),Z0=(...s)=>I.unlink(...s),J0=(...s)=>I.createLazyFile(...s),j0=(...s)=>I.createDevice(...s),K0=s=>xa(s),Q0=s=>Ql(s),e_=s=>{var a=ue(),f=ya(4),_=ya(4);Xf(s,f,_);var S=Pe[f>>2],w=Pe[_>>2],D=Hn(S);Kn(S);var L;return w&&(L=Hn(w),Kn(w)),se(a),[D,L]},Nf=s=>e_(s);I.createPreloadedFile=ln,I.staticInit(),lg(),_g(),F(vi.length===10),t.noExitRuntime&&(_e=t.noExitRuntime),t.preloadPlugins&&(Lt=t.preloadPlugins),t.print&&(E=t.print),t.printErr&&(M=t.printErr),t.wasmBinary&&(P=t.wasmBinary),i_(),t.arguments&&(u=t.arguments),t.thisProgram&&(h=t.thisProgram),F(typeof t.memoryInitializerPrefixURL>"u","Module.memoryInitializerPrefixURL option was removed, use Module.locateFile instead"),F(typeof t.pthreadMainPrefixURL>"u","Module.pthreadMainPrefixURL option was removed, use Module.locateFile instead"),F(typeof t.cdInitializerPrefixURL>"u","Module.cdInitializerPrefixURL option was removed, use Module.locateFile instead"),F(typeof t.filePackagePrefixURL>"u","Module.filePackagePrefixURL option was removed, use Module.locateFile instead"),F(typeof t.read>"u","Module.read option was removed"),F(typeof t.readAsync>"u","Module.readAsync option was removed (modify readAsync in JS)"),F(typeof t.readBinary>"u","Module.readBinary option was removed (modify readBinary in JS)"),F(typeof t.setWindowTitle>"u","Module.setWindowTitle option was removed (modify emscripten_set_window_title in JS)"),F(typeof t.TOTAL_MEMORY>"u","Module.TOTAL_MEMORY has been renamed Module.INITIAL_MEMORY"),F(typeof t.ENVIRONMENT>"u","Module.ENVIRONMENT has been deprecated. To force the environment, use the ENVIRONMENT compile-time option (for example, -sENVIRONMENT=web or -sENVIRONMENT=node)"),F(typeof t.STACK_SIZE>"u","STACK_SIZE can no longer be set at runtime.  Use -sSTACK_SIZE at link time"),F(typeof t.wasmMemory>"u","Use of `wasmMemory` detected.  Use -sIMPORTED_MEMORY to define wasmMemory externally"),F(typeof t.INITIAL_MEMORY>"u","Detected runtime INITIAL_MEMORY setting.  Use -sIMPORTED_MEMORY to define wasmMemory dynamically"),t.addRunDependency=pe,t.removeRunDependency=ye,t.ccall=Uf,t.cwrap=$0,t.FS_createPreloadedFile=ln,t.FS_unlink=Z0,t.FS_createPath=Y0,t.FS_createDevice=j0,t.FS=I,t.FS_createDataFile=Et,t.FS_createLazyFile=J0,t.MEMFS=Xe;var t_=["writeI53ToI64","writeI53ToI64Clamped","writeI53ToI64Signaling","writeI53ToU64Clamped","writeI53ToU64Signaling","readI53FromI64","readI53FromU64","convertI32PairToI53","convertI32PairToI53Checked","convertU32PairToI53","getTempRet0","zeroMemory","withStackSave","inetPton4","inetNtop4","inetPton6","inetNtop6","readSockaddr","writeSockaddr","emscriptenLog","runMainThreadEmAsm","jstoi_q","autoResumeAudioContext","getDynCaller","dynCall","handleException","runtimeKeepalivePush","runtimeKeepalivePop","callUserCallback","maybeExit","asmjsMangle","HandleAllocator","getNativeTypeSize","addOnInit","addOnPostCtor","addOnPreMain","addOnExit","STACK_SIZE","STACK_ALIGN","POINTER_SIZE","ASSERTIONS","uleb128Encode","sigToWasmTypes","generateFuncType","convertJsFunctionToWasm","getEmptyTableSlot","updateTableMap","getFunctionAddress","addFunction","removeFunction","reallyNegative","unSign","strLen","reSign","formatString","intArrayToString","stringToAscii","stringToNewUTF8","registerKeyEventCallback","maybeCStringToJsString","findEventTarget","getBoundingClientRect","fillMouseEventData","registerMouseEventCallback","registerWheelEventCallback","registerUiEventCallback","registerFocusEventCallback","fillDeviceOrientationEventData","registerDeviceOrientationEventCallback","fillDeviceMotionEventData","registerDeviceMotionEventCallback","screenOrientation","fillOrientationChangeEventData","registerOrientationChangeEventCallback","fillFullscreenChangeEventData","registerFullscreenChangeEventCallback","JSEvents_requestFullscreen","JSEvents_resizeCanvasForFullscreen","registerRestoreOldStyle","hideEverythingExceptGivenElement","restoreHiddenElements","setLetterbox","softFullscreenResizeWebGLRenderTarget","doRequestFullscreen","fillPointerlockChangeEventData","registerPointerlockChangeEventCallback","registerPointerlockErrorEventCallback","requestPointerLock","fillVisibilityChangeEventData","registerVisibilityChangeEventCallback","registerTouchEventCallback","fillGamepadEventData","registerGamepadEventCallback","registerBeforeUnloadEventCallback","fillBatteryEventData","battery","registerBatteryEventCallback","setCanvasElementSize","getCanvasElementSize","jsStackTrace","getCallstack","convertPCtoSourceLocation","wasiRightsToMuslOFlags","wasiOFlagsToMuslOFlags","safeSetTimeout","setImmediateWrapped","safeRequestAnimationFrame","clearImmediateWrapped","registerPostMainLoop","registerPreMainLoop","getPromise","makePromise","idsToPromises","makePromiseCallback","Browser_asyncPrepareDataCounter","arraySum","addDays","getSocketFromFD","getSocketAddress","FS_mkdirTree","_setNetworkCallback","heapObjectForWebGLType","toTypedArrayIndex","webgl_enable_ANGLE_instanced_arrays","webgl_enable_OES_vertex_array_object","webgl_enable_WEBGL_draw_buffers","webgl_enable_WEBGL_multi_draw","webgl_enable_EXT_polygon_offset_clamp","webgl_enable_EXT_clip_control","webgl_enable_WEBGL_polygon_mode","emscriptenWebGLGet","computeUnpackAlignedImageSize","colorChannelsInGlTextureFormat","emscriptenWebGLGetTexPixelData","emscriptenWebGLGetUniform","webglGetUniformLocation","webglPrepareUniformLocationsBeforeFirstUse","webglGetLeftBracePos","emscriptenWebGLGetVertexAttrib","__glGetActiveAttribOrUniform","writeGLArray","registerWebGlEventCallback","runAndAbortIfError","ALLOC_NORMAL","ALLOC_STACK","allocate","writeStringToMemory","writeAsciiToMemory","demangle","stackTrace","getFunctionArgsName","createJsInvokerSignature","PureVirtualError","registerInheritedInstance","unregisterInheritedInstance","getInheritedInstanceCount","getLiveInheritedInstances","setDelayFunction","count_emval_handles"];t_.forEach(Ne);var n_=["run","out","err","callMain","abort","wasmMemory","wasmExports","HEAPF32","HEAPF64","HEAP8","HEAPU8","HEAP16","HEAPU16","HEAP32","HEAPU32","HEAP64","HEAPU64","writeStackCookie","checkStackCookie","INT53_MAX","INT53_MIN","bigintToI53Checked","stackSave","stackRestore","stackAlloc","setTempRet0","ptrToString","exitJS","getHeapMax","growMemory","ENV","ERRNO_CODES","strError","DNS","Protocols","Sockets","timers","warnOnce","readEmAsmArgsArray","readEmAsmArgs","runEmAsmFunction","getExecutableName","keepRuntimeAlive","asyncLoad","alignMemory","mmapAlloc","wasmTable","getUniqueRunDependency","noExitRuntime","addOnPreRun","addOnPostRun","freeTableIndexes","functionsInTableMap","setValue","getValue","PATH","PATH_FS","UTF8Decoder","UTF8ArrayToString","UTF8ToString","stringToUTF8Array","stringToUTF8","lengthBytesUTF8","intArrayFromString","AsciiToString","UTF16Decoder","UTF16ToString","stringToUTF16","lengthBytesUTF16","UTF32ToString","stringToUTF32","lengthBytesUTF32","stringToUTF8OnStack","writeArrayToMemory","JSEvents","specialHTMLTargets","findCanvasEventTarget","currentFullscreenStrategy","restoreOldWindowedStyle","UNWIND_CACHE","ExitStatus","getEnvStrings","checkWasiClock","doReadv","doWritev","initRandomFill","randomFill","emSetImmediate","emClearImmediate_deps","emClearImmediate","promiseMap","uncaughtExceptionCount","exceptionLast","exceptionCaught","ExceptionInfo","findMatchingCatch","getExceptionMessageCommon","Browser","requestFullscreen","requestFullScreen","setCanvasSize","getUserMedia","createContext","getPreloadedImageData__data","wget","MONTH_DAYS_REGULAR","MONTH_DAYS_LEAP","MONTH_DAYS_REGULAR_CUMULATIVE","MONTH_DAYS_LEAP_CUMULATIVE","isLeapYear","ydayFromDate","SYSCALLS","preloadPlugins","FS_modeStringToFlags","FS_getMode","FS_stdin_getChar_buffer","FS_stdin_getChar","FS_readFile","FS_root","FS_mounts","FS_devices","FS_streams","FS_nextInode","FS_nameTable","FS_currentPath","FS_initialized","FS_ignorePermissions","FS_filesystems","FS_syncFSRequests","FS_readFiles","FS_lookupPath","FS_getPath","FS_hashName","FS_hashAddNode","FS_hashRemoveNode","FS_lookupNode","FS_createNode","FS_destroyNode","FS_isRoot","FS_isMountpoint","FS_isFile","FS_isDir","FS_isLink","FS_isChrdev","FS_isBlkdev","FS_isFIFO","FS_isSocket","FS_flagsToPermissionString","FS_nodePermissions","FS_mayLookup","FS_mayCreate","FS_mayDelete","FS_mayOpen","FS_checkOpExists","FS_nextfd","FS_getStreamChecked","FS_getStream","FS_createStream","FS_closeStream","FS_dupStream","FS_doSetAttr","FS_chrdev_stream_ops","FS_major","FS_minor","FS_makedev","FS_registerDevice","FS_getDevice","FS_getMounts","FS_syncfs","FS_mount","FS_unmount","FS_lookup","FS_mknod","FS_statfs","FS_statfsStream","FS_statfsNode","FS_create","FS_mkdir","FS_mkdev","FS_symlink","FS_rename","FS_rmdir","FS_readdir","FS_readlink","FS_stat","FS_fstat","FS_lstat","FS_doChmod","FS_chmod","FS_lchmod","FS_fchmod","FS_doChown","FS_chown","FS_lchown","FS_fchown","FS_doTruncate","FS_truncate","FS_ftruncate","FS_utime","FS_open","FS_close","FS_isClosed","FS_llseek","FS_read","FS_write","FS_mmap","FS_msync","FS_ioctl","FS_writeFile","FS_cwd","FS_chdir","FS_createDefaultDirectories","FS_createDefaultDevices","FS_createSpecialDirectories","FS_createStandardStreams","FS_staticInit","FS_init","FS_quit","FS_findObject","FS_analyzePath","FS_createFile","FS_forceLoadFile","FS_absolutePath","FS_createFolder","FS_createLink","FS_joinPath","FS_mmapAlloc","FS_standardizePath","TTY","PIPEFS","SOCKFS","tempFixedLengthArray","miniTempWebGLFloatBuffers","miniTempWebGLIntBuffers","GL","AL","GLUT","EGL","GLEW","IDBStore","SDL","SDL_gfx","allocateUTF8","allocateUTF8OnStack","print","printErr","jstoi_s","InternalError","BindingError","throwInternalError","throwBindingError","registeredTypes","awaitingDependencies","typeDependencies","tupleRegistrations","structRegistrations","sharedRegisterType","whenDependentTypesAreResolved","getTypeName","getFunctionName","heap32VectorToArray","requireRegisteredType","usesDestructorStack","checkArgCount","getRequiredArgCount","createJsInvoker","UnboundTypeError","GenericWireTypeSize","EmValType","EmValOptionalType","throwUnboundTypeError","ensureOverloadTable","exposePublicSymbol","replacePublicSymbol","createNamedFunction","embindRepr","registeredInstances","getBasestPointer","getInheritedInstance","registeredPointers","registerType","integerReadValueFromPointer","enumReadValueFromPointer","floatReadValueFromPointer","assertIntegerRange","readPointer","runDestructors","craftInvokerFunction","embind__requireFunction","genericPointerToWireType","constNoSmartPtrRawPointerToWireType","nonConstNoSmartPtrRawPointerToWireType","init_RegisteredPointer","RegisteredPointer","RegisteredPointer_fromWireType","runDestructor","releaseClassHandle","finalizationRegistry","detachFinalizer_deps","detachFinalizer","attachFinalizer","makeClassHandle","init_ClassHandle","ClassHandle","throwInstanceAlreadyDeleted","deletionQueue","flushPendingDeletes","delayFunction","RegisteredClass","shallowCopyInternalPointer","downcastPointer","upcastPointer","validateThis","char_0","char_9","makeLegalFunctionName","emval_freelist","emval_handles","emval_symbols","getStringOrSymbol","Emval","emval_get_global","emval_returnValue","emval_lookupTypes","emval_methodCallers","emval_addMethodCaller"];n_.forEach(qe),t.incrementExceptionRefcount=K0,t.decrementExceptionRefcount=Q0,t.getExceptionMessage=Nf;function i_(){H("fetchSettings")}var Of={707192:()=>{typeof t<"u"&&"mjDISABLESTRING mjENABLESTRING mjFRAMESTRING mjLABELSTRING mjRNDSTRING mjTIMERSTRING mjVISSTRING".split(" ").forEach(function(s){Object.defineProperty(t,s,{get:function(){return t["get_"+s]()},set:function(a){},enumerable:!0,configurable:!0})})}},kf=$("___getTypeName"),Jl=$("_malloc"),r_=$("___cxa_free_exception"),jl=$("_fflush"),Kn=$("_free"),Kl=$("_emscripten_stack_get_end"),s_=$("_emscripten_stack_get_base"),Bf=$("_strerror"),xe=$("_setThrew"),zf=$("__emscripten_tempret_set"),Vf=$("_emscripten_stack_init"),o_=$("_emscripten_stack_get_free"),Hf=$("__emscripten_stack_restore"),Gf=$("__emscripten_stack_alloc"),Wf=$("_emscripten_stack_get_current"),Ql=$("___cxa_decrement_exception_refcount"),xa=$("___cxa_increment_exception_refcount"),Xf=$("___get_exception_message"),qf=$("___cxa_can_catch"),$f=$("___cxa_get_exception_ptr");function a_(s){kf=ke("__getTypeName",1),Jl=ke("malloc",1),r_=ke("__cxa_free_exception",1),jl=ke("fflush",1),Kn=ke("free",1),Kl=s.emscripten_stack_get_end,s_=s.emscripten_stack_get_base,Bf=ke("strerror",1),xe=ke("setThrew",2),zf=ke("_emscripten_tempret_set",1),Vf=s.emscripten_stack_init,o_=s.emscripten_stack_get_free,Hf=s._emscripten_stack_restore,Gf=s._emscripten_stack_alloc,Wf=s.emscripten_stack_get_current,Ql=ke("__cxa_decrement_exception_refcount",1),xa=ke("__cxa_increment_exception_refcount",1),Xf=ke("__get_exception_message",3),qf=ke("__cxa_can_catch",3),$f=ke("__cxa_get_exception_ptr",1)}var Yf={__assert_fail:Oi,__cxa_begin_catch:ia,__cxa_current_primary_exception:ts,__cxa_end_catch:ns,__cxa_find_matching_catch_2:Nl,__cxa_find_matching_catch_3:Ol,__cxa_find_matching_catch_4:kl,__cxa_rethrow:ra,__cxa_rethrow_primary_exception:Bl,__cxa_throw:k,__cxa_uncaught_exceptions:Q,__resumeException:ae,__syscall_dup3:en,__syscall_fcntl64:ki,__syscall_fstat64:qm,__syscall_ioctl:$m,__syscall_lstat64:Ym,__syscall_newfstatat:Zm,__syscall_openat:Jm,__syscall_stat64:jm,_abort_js:Km,_embind_register_bigint:eg,_embind_register_bool:tg,_embind_register_class:yg,_embind_register_class_class_function:Mg,_embind_register_class_constructor:wg,_embind_register_class_function:Eg,_embind_register_class_property:Tg,_embind_register_constant:Ag,_embind_register_emval:Ef,_embind_register_enum:Rg,_embind_register_enum_value:Pg,_embind_register_float:Dg,_embind_register_function:Fg,_embind_register_integer:Lg,_embind_register_memory_view:Ug,_embind_register_optional:Og,_embind_register_std_string:kg,_embind_register_std_wstring:Xg,_embind_register_user_type:qg,_embind_register_void:$g,_emscripten_throw_longjmp:Yg,_emval_as:Zg,_emval_as_int64:Jg,_emval_call:jg,_emval_call_method:Qg,_emval_decref:ql,_emval_get_global:e0,_emval_get_method_caller:i0,_emval_get_property:r0,_emval_incref:s0,_emval_is_number:o0,_emval_is_string:a0,_emval_new_array:c0,_emval_new_cstring:l0,_emval_run_destructors:h0,_emval_take_value:u0,_emval_throw:f0,_localtime_js:v0,_mktime_js:y0,_tzset_js:x0,clock_time_get:M0,emscripten_asm_const_int:T0,emscripten_date_now:If,emscripten_get_heap_max:A0,emscripten_get_now:Pf,emscripten_resize_heap:P0,environ_get:D0,environ_sizes_get:F0,exit:N0,fd_close:O0,fd_read:B0,fd_seek:z0,fd_write:H0,invoke_ddd:zv,invoke_dddi:K_,invoke_dddidi:Q_,invoke_ddidi:j_,invoke_di:ev,invoke_didd:Rv,invoke_dii:H_,invoke_diii:b_,invoke_diiii:J_,invoke_diiiidd:Y_,invoke_diiiidi:E_,invoke_diiiii:g_,invoke_diiiiii:I_,invoke_diiiiiii:tv,invoke_diiiiiiiii:R_,invoke_diiiiiiiiiiii:P_,invoke_fiii:Yv,invoke_i:__,invoke_id:pv,invoke_ii:h_,invoke_iid:uv,invoke_iidiii:B_,invoke_iidiiid:O_,invoke_iidiiiiidi:z_,invoke_iii:c_,invoke_iiid:V_,invoke_iiididdddddd:k_,invoke_iiidiiiiiiii:N_,invoke_iiii:d_,invoke_iiiidddiiiii:iv,invoke_iiiii:S_,invoke_iiiiid:Tv,invoke_iiiiii:yv,invoke_iiiiiii:dv,invoke_iiiiiiii:hv,invoke_iiiiiiiidd:Av,invoke_iiiiiiiii:$_,invoke_iiiiiiiiid:Bv,invoke_iiiiiiiiii:_v,invoke_iiiiiiiiiidddiiiiiiiii:U_,invoke_iiiiiiiiiii:mv,invoke_iiiiiiiiiiii:Zv,invoke_iiiiiiiiiiiii:$v,invoke_iiiiiiiiiiiiii:Dv,invoke_iiij:vv,invoke_iiji:gv,invoke_j:Xv,invoke_ji:Ov,invoke_jiiii:xv,invoke_jij:Fv,invoke_v:f_,invoke_vi:u_,invoke_vid:fv,invoke_viddd:Sv,invoke_vidddd:bv,invoke_vidi:Z_,invoke_vidiii:F_,invoke_vif:Gv,invoke_vii:m_,invoke_viid:X_,invoke_viiddidi:Ev,invoke_viiddii:nv,invoke_viidi:W_,invoke_viidii:w_,invoke_viidiii:cv,invoke_viidiiid:ov,invoke_viidiiiii:L_,invoke_viidiiiiidi:lv,invoke_viidiiiiiiii:D_,invoke_viii:l_,invoke_viiid:A_,invoke_viiidd:Mv,invoke_viiidi:G_,invoke_viiididdddddd:av,invoke_viiidiiiiiiii:sv,invoke_viiii:y_,invoke_viiiiddd:wv,invoke_viiiidi:Vv,invoke_viiiifi:Hv,invoke_viiiii:p_,invoke_viiiiid:T_,invoke_viiiiii:v_,invoke_viiiiiii:M_,invoke_viiiiiiii:q_,invoke_viiiiiiiii:Cv,invoke_viiiiiiiiii:Pv,invoke_viiiiiiiiiidddiiiiiiiii:rv,invoke_viiiiiiiiiiid:C_,invoke_viiiiiiiiiiii:kv,invoke_viiiiiiiiiiiii:Lv,invoke_viiiiiiiiiiiiii:Uv,invoke_viiiiiiiiiiiiiii:Jv,invoke_viiiiiiiiiiiiiiiiii:Nv,invoke_viiij:x_,invoke_viij:Wv,invoke_viijii:qv,invoke_vij:Iv,llvm_eh_typeid_for:G0},Dr=await Fe();function c_(s,a,f){var _=ue();try{return Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function l_(s,a,f,_){var S=ue();try{Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function h_(s,a){var f=ue();try{return Se(s)(a)}catch(_){if(se(f),!(_ instanceof N))throw _;xe(1,0)}}function u_(s,a){var f=ue();try{Se(s)(a)}catch(_){if(se(f),!(_ instanceof N))throw _;xe(1,0)}}function f_(s){var a=ue();try{Se(s)()}catch(f){if(se(a),!(f instanceof N))throw f;xe(1,0)}}function d_(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function p_(s,a,f,_,S,w){var D=ue();try{Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function m_(s,a,f){var _=ue();try{Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function g_(s,a,f,_,S,w){var D=ue();try{return Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function __(s){var a=ue();try{return Se(s)()}catch(f){if(se(a),!(f instanceof N))throw f;xe(1,0)}}function v_(s,a,f,_,S,w,D){var L=ue();try{Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function y_(s,a,f,_,S){var w=ue();try{Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function x_(s,a,f,_,S){var w=ue();try{Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function S_(s,a,f,_,S){var w=ue();try{return Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function b_(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function M_(s,a,f,_,S,w,D,L){var z=ue();try{Se(s)(a,f,_,S,w,D,L)}catch(J){if(se(z),!(J instanceof N))throw J;xe(1,0)}}function w_(s,a,f,_,S,w){var D=ue();try{Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function E_(s,a,f,_,S,w,D){var L=ue();try{return Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function T_(s,a,f,_,S,w,D){var L=ue();try{Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function A_(s,a,f,_,S){var w=ue();try{Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function C_(s,a,f,_,S,w,D,L,z,J,ne,le,de){var fe=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de)}catch(ve){if(se(fe),!(ve instanceof N))throw ve;xe(1,0)}}function R_(s,a,f,_,S,w,D,L,z,J){var ne=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J)}catch(le){if(se(ne),!(le instanceof N))throw le;xe(1,0)}}function P_(s,a,f,_,S,w,D,L,z,J,ne,le,de){var fe=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de)}catch(ve){if(se(fe),!(ve instanceof N))throw ve;xe(1,0)}}function I_(s,a,f,_,S,w,D){var L=ue();try{return Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function D_(s,a,f,_,S,w,D,L,z,J,ne,le){var de=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le)}catch(fe){if(se(de),!(fe instanceof N))throw fe;xe(1,0)}}function F_(s,a,f,_,S,w){var D=ue();try{Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function L_(s,a,f,_,S,w,D,L,z){var J=ue();try{Se(s)(a,f,_,S,w,D,L,z)}catch(ne){if(se(J),!(ne instanceof N))throw ne;xe(1,0)}}function U_(s,a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe,vt,mt,Bt,wt,Mn,tn){var Dn=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe,vt,mt,Bt,wt,Mn,tn)}catch(Nt){if(se(Dn),!(Nt instanceof N))throw Nt;xe(1,0)}}function N_(s,a,f,_,S,w,D,L,z,J,ne,le){var de=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le)}catch(fe){if(se(de),!(fe instanceof N))throw fe;xe(1,0)}}function O_(s,a,f,_,S,w,D){var L=ue();try{return Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function k_(s,a,f,_,S,w,D,L,z,J,ne,le){var de=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le)}catch(fe){if(se(de),!(fe instanceof N))throw fe;xe(1,0)}}function B_(s,a,f,_,S,w){var D=ue();try{return Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function z_(s,a,f,_,S,w,D,L,z,J){var ne=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J)}catch(le){if(se(ne),!(le instanceof N))throw le;xe(1,0)}}function V_(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function H_(s,a,f){var _=ue();try{return Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function G_(s,a,f,_,S,w){var D=ue();try{Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function W_(s,a,f,_,S){var w=ue();try{Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function X_(s,a,f,_){var S=ue();try{Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function q_(s,a,f,_,S,w,D,L,z){var J=ue();try{Se(s)(a,f,_,S,w,D,L,z)}catch(ne){if(se(J),!(ne instanceof N))throw ne;xe(1,0)}}function $_(s,a,f,_,S,w,D,L,z){var J=ue();try{return Se(s)(a,f,_,S,w,D,L,z)}catch(ne){if(se(J),!(ne instanceof N))throw ne;xe(1,0)}}function Y_(s,a,f,_,S,w,D){var L=ue();try{return Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function Z_(s,a,f,_){var S=ue();try{Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function J_(s,a,f,_,S){var w=ue();try{return Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function j_(s,a,f,_,S){var w=ue();try{return Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function K_(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function Q_(s,a,f,_,S,w){var D=ue();try{return Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function ev(s,a){var f=ue();try{return Se(s)(a)}catch(_){if(se(f),!(_ instanceof N))throw _;xe(1,0)}}function tv(s,a,f,_,S,w,D,L){var z=ue();try{return Se(s)(a,f,_,S,w,D,L)}catch(J){if(se(z),!(J instanceof N))throw J;xe(1,0)}}function nv(s,a,f,_,S,w,D){var L=ue();try{Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function iv(s,a,f,_,S,w,D,L,z,J,ne,le){var de=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le)}catch(fe){if(se(de),!(fe instanceof N))throw fe;xe(1,0)}}function rv(s,a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe,vt,mt,Bt,wt,Mn,tn,Dn){var Nt=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe,vt,mt,Bt,wt,Mn,tn,Dn)}catch(to){if(se(Nt),!(to instanceof N))throw to;xe(1,0)}}function sv(s,a,f,_,S,w,D,L,z,J,ne,le,de){var fe=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de)}catch(ve){if(se(fe),!(ve instanceof N))throw ve;xe(1,0)}}function ov(s,a,f,_,S,w,D,L){var z=ue();try{Se(s)(a,f,_,S,w,D,L)}catch(J){if(se(z),!(J instanceof N))throw J;xe(1,0)}}function av(s,a,f,_,S,w,D,L,z,J,ne,le,de){var fe=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de)}catch(ve){if(se(fe),!(ve instanceof N))throw ve;xe(1,0)}}function cv(s,a,f,_,S,w,D){var L=ue();try{Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function lv(s,a,f,_,S,w,D,L,z,J,ne){var le=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne)}catch(de){if(se(le),!(de instanceof N))throw de;xe(1,0)}}function hv(s,a,f,_,S,w,D,L){var z=ue();try{return Se(s)(a,f,_,S,w,D,L)}catch(J){if(se(z),!(J instanceof N))throw J;xe(1,0)}}function uv(s,a,f){var _=ue();try{return Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function fv(s,a,f){var _=ue();try{Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function dv(s,a,f,_,S,w,D){var L=ue();try{return Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function pv(s,a){var f=ue();try{return Se(s)(a)}catch(_){if(se(f),!(_ instanceof N))throw _;xe(1,0)}}function mv(s,a,f,_,S,w,D,L,z,J,ne){var le=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne)}catch(de){if(se(le),!(de instanceof N))throw de;xe(1,0)}}function gv(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function _v(s,a,f,_,S,w,D,L,z,J){var ne=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J)}catch(le){if(se(ne),!(le instanceof N))throw le;xe(1,0)}}function vv(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function yv(s,a,f,_,S,w){var D=ue();try{return Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function xv(s,a,f,_,S){var w=ue();try{return Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;return xe(1,0),0n}}function Sv(s,a,f,_,S){var w=ue();try{Se(s)(a,f,_,S)}catch(D){if(se(w),!(D instanceof N))throw D;xe(1,0)}}function bv(s,a,f,_,S,w){var D=ue();try{Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function Mv(s,a,f,_,S,w){var D=ue();try{Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function wv(s,a,f,_,S,w,D,L){var z=ue();try{Se(s)(a,f,_,S,w,D,L)}catch(J){if(se(z),!(J instanceof N))throw J;xe(1,0)}}function Ev(s,a,f,_,S,w,D,L){var z=ue();try{Se(s)(a,f,_,S,w,D,L)}catch(J){if(se(z),!(J instanceof N))throw J;xe(1,0)}}function Tv(s,a,f,_,S,w){var D=ue();try{return Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function Av(s,a,f,_,S,w,D,L,z,J){var ne=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J)}catch(le){if(se(ne),!(le instanceof N))throw le;xe(1,0)}}function Cv(s,a,f,_,S,w,D,L,z,J){var ne=ue();try{Se(s)(a,f,_,S,w,D,L,z,J)}catch(le){if(se(ne),!(le instanceof N))throw le;xe(1,0)}}function Rv(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function Pv(s,a,f,_,S,w,D,L,z,J,ne){var le=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne)}catch(de){if(se(le),!(de instanceof N))throw de;xe(1,0)}}function Iv(s,a,f){var _=ue();try{Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function Dv(s,a,f,_,S,w,D,L,z,J,ne,le,de,fe){var ve=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de,fe)}catch(Qe){if(se(ve),!(Qe instanceof N))throw Qe;xe(1,0)}}function Fv(s,a,f){var _=ue();try{return Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;return xe(1,0),0n}}function Lv(s,a,f,_,S,w,D,L,z,J,ne,le,de,fe){var ve=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de,fe)}catch(Qe){if(se(ve),!(Qe instanceof N))throw Qe;xe(1,0)}}function Uv(s,a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve){var Qe=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve)}catch(vt){if(se(Qe),!(vt instanceof N))throw vt;xe(1,0)}}function Nv(s,a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe,vt,mt,Bt){var wt=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe,vt,mt,Bt)}catch(Mn){if(se(wt),!(Mn instanceof N))throw Mn;xe(1,0)}}function Ov(s,a){var f=ue();try{return Se(s)(a)}catch(_){if(se(f),!(_ instanceof N))throw _;return xe(1,0),0n}}function kv(s,a,f,_,S,w,D,L,z,J,ne,le,de){var fe=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de)}catch(ve){if(se(fe),!(ve instanceof N))throw ve;xe(1,0)}}function Bv(s,a,f,_,S,w,D,L,z,J){var ne=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J)}catch(le){if(se(ne),!(le instanceof N))throw le;xe(1,0)}}function zv(s,a,f){var _=ue();try{return Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function Vv(s,a,f,_,S,w,D){var L=ue();try{Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function Hv(s,a,f,_,S,w,D){var L=ue();try{Se(s)(a,f,_,S,w,D)}catch(z){if(se(L),!(z instanceof N))throw z;xe(1,0)}}function Gv(s,a,f){var _=ue();try{Se(s)(a,f)}catch(S){if(se(_),!(S instanceof N))throw S;xe(1,0)}}function Wv(s,a,f,_){var S=ue();try{Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function Xv(s){var a=ue();try{return Se(s)()}catch(f){if(se(a),!(f instanceof N))throw f;return xe(1,0),0n}}function qv(s,a,f,_,S,w){var D=ue();try{Se(s)(a,f,_,S,w)}catch(L){if(se(D),!(L instanceof N))throw L;xe(1,0)}}function $v(s,a,f,_,S,w,D,L,z,J,ne,le,de){var fe=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de)}catch(ve){if(se(fe),!(ve instanceof N))throw ve;xe(1,0)}}function Yv(s,a,f,_){var S=ue();try{return Se(s)(a,f,_)}catch(w){if(se(S),!(w instanceof N))throw w;xe(1,0)}}function Zv(s,a,f,_,S,w,D,L,z,J,ne,le){var de=ue();try{return Se(s)(a,f,_,S,w,D,L,z,J,ne,le)}catch(fe){if(se(de),!(fe instanceof N))throw fe;xe(1,0)}}function Jv(s,a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe){var vt=ue();try{Se(s)(a,f,_,S,w,D,L,z,J,ne,le,de,fe,ve,Qe)}catch(mt){if(se(vt),!(mt instanceof N))throw mt;xe(1,0)}}var Zf;function jv(){Vf(),A()}function eh(){if(Ct>0){V=eh;return}if(jv(),Be(),Ct>0){V=eh;return}function s(){F(!Zf),Zf=!0,t.calledRun=!0,!C&&(ht(),ot?.(t),t.onRuntimeInitialized?.(),q("onRuntimeInitialized"),F(!t._main,'compiled without a main, but one is present. if you added it from JS, use Module["onRuntimeInitialized"]'),Vt())}t.setStatus?(t.setStatus("Running..."),setTimeout(()=>{setTimeout(()=>t.setStatus(""),1),s()},1)):s(),B()}function Kv(){var s=E,a=M,f=!1;E=M=_=>{f=!0};try{jl(0),["stdout","stderr"].forEach(_=>{var S=I.analyzePath("/dev/"+_);if(S){var w=S.object,D=w.rdev,L=st.ttys[D];L?.output?.length&&(f=!0)}})}catch{}E=s,M=a,f&&pt("stdio streams had content in them that was not flushed. you should set EXIT_RUNTIME to 1 (see the Emscripten FAQ), or make sure to emit a newline when you printf etc.")}function Qv(){if(t.preInit)for(typeof t.preInit=="function"&&(t.preInit=[t.preInit]);t.preInit.length>0;)t.preInit.shift()();q("preInit")}Qv(),eh(),ze?e=t:e=new Promise((s,a)=>{ot=s,et=a});for(let s of Object.keys(t))s in i||Object.defineProperty(i,s,{configurable:!0,get(){oe(`Access to module property ('${s}') is no longer possible via the module constructor argument; Instead, use the result of the module constructor.`)}});return e}),Dd=Hy;async function oE(){let i=await fetch(new URL("engine.wasm",import.meta.url));if(!i.ok)throw Error("Unable to load the MuJoCo engine ("+i.status+")");return await Dd({wasmBinary:new Uint8Array(await i.arrayBuffer())})}var ip=0,uu=1,rp=2;var fu=1,sp=2,Fi=3,ci=0,cn=1,bn=2,Qi=0,Vr=1,du=2,pu=3,mu=4,op=5,gr=100,ap=101,cp=102,lp=103,hp=104,up=200,fp=201,dp=202,pp=203,oc=204,ac=205,mp=206,gp=207,_p=208,vp=209,yp=210,xp=211,Sp=212,bp=213,Mp=214,Pc=0,Ic=1,Dc=2,Hr=3,Fc=4,Lc=5,Uc=6,Nc=7,Oc=0,wp=1,Ep=2,er=0,Tp=1,Ap=2,Cp=3,Rp=4,Pp=5,Ip=6,Dp=7;var gu=300,qr=301,$r=302,kc=303,Bc=304,qo=306,Ps=1e3,mr=1001,cc=1002,Cn=1003,Fp=1004;var $o=1005;var Bn=1006,zc=1007;var Li=1008;var fi=1009,_u=1010,vu=1011,ks=1012,Vc=1013,Sr=1014,di=1015,Bs=1016,Hc=1017,Gc=1018,zs=1020,yu=35902,xu=35899,Su=1021,bu=1022,Rn=1023,Is=1026,Vs=1027,Wc=1028,Xc=1029,Mu=1030,qc=1031;var $c=1033,Yo=33776,Zo=33777,Jo=33778,jo=33779,Yc=35840,Zc=35841,Jc=35842,jc=35843,Kc=36196,Qc=37492,el=37496,tl=37808,nl=37809,il=37810,rl=37811,sl=37812,ol=37813,al=37814,cl=37815,ll=37816,hl=37817,ul=37818,fl=37819,dl=37820,pl=37821,ml=36492,gl=36494,_l=36495,vl=36283,yl=36284,xl=36285,Sl=36286;var xo=2300,lc=2301,sc=2302,Zh=2400,Jh=2401,jh=2402;var Lp=3200,Up=3201;var bl=0,Np=1,tr="",vn="srgb",Gr="srgb-linear",So="linear",Pt="srgb";var zr=7680;var Kh=519,Op=512,kp=513,Bp=514,wu=515,zp=516,Vp=517,Hp=518,Gp=519,Qh=35044,Gy=35048;var Eu="300 es",oi=2e3,bo=2001;var ji=class{addEventListener(e,t){this._listeners===void 0&&(this._listeners={});let n=this._listeners;n[e]===void 0&&(n[e]=[]),n[e].indexOf(t)===-1&&n[e].push(t)}hasEventListener(e,t){let n=this._listeners;return n===void 0?!1:n[e]!==void 0&&n[e].indexOf(t)!==-1}removeEventListener(e,t){let n=this._listeners;if(n===void 0)return;let r=n[e];if(r!==void 0){let o=r.indexOf(t);o!==-1&&r.splice(o,1)}}dispatchEvent(e){let t=this._listeners;if(t===void 0)return;let n=t[e.type];if(n!==void 0){e.target=this;let r=n.slice(0);for(let o=0,c=r.length;o<c;o++)r[o].call(this,e);e.target=null}}},dn=["00","01","02","03","04","05","06","07","08","09","0a","0b","0c","0d","0e","0f","10","11","12","13","14","15","16","17","18","19","1a","1b","1c","1d","1e","1f","20","21","22","23","24","25","26","27","28","29","2a","2b","2c","2d","2e","2f","30","31","32","33","34","35","36","37","38","39","3a","3b","3c","3d","3e","3f","40","41","42","43","44","45","46","47","48","49","4a","4b","4c","4d","4e","4f","50","51","52","53","54","55","56","57","58","59","5a","5b","5c","5d","5e","5f","60","61","62","63","64","65","66","67","68","69","6a","6b","6c","6d","6e","6f","70","71","72","73","74","75","76","77","78","79","7a","7b","7c","7d","7e","7f","80","81","82","83","84","85","86","87","88","89","8a","8b","8c","8d","8e","8f","90","91","92","93","94","95","96","97","98","99","9a","9b","9c","9d","9e","9f","a0","a1","a2","a3","a4","a5","a6","a7","a8","a9","aa","ab","ac","ad","ae","af","b0","b1","b2","b3","b4","b5","b6","b7","b8","b9","ba","bb","bc","bd","be","bf","c0","c1","c2","c3","c4","c5","c6","c7","c8","c9","ca","cb","cc","cd","ce","cf","d0","d1","d2","d3","d4","d5","d6","d7","d8","d9","da","db","dc","dd","de","df","e0","e1","e2","e3","e4","e5","e6","e7","e8","e9","ea","eb","ec","ed","ee","ef","f0","f1","f2","f3","f4","f5","f6","f7","f8","f9","fa","fb","fc","fd","fe","ff"];var wh=Math.PI/180,hc=180/Math.PI;function Ko(){let i=Math.random()*4294967295|0,e=Math.random()*4294967295|0,t=Math.random()*4294967295|0,n=Math.random()*4294967295|0;return(dn[i&255]+dn[i>>8&255]+dn[i>>16&255]+dn[i>>24&255]+"-"+dn[e&255]+dn[e>>8&255]+"-"+dn[e>>16&15|64]+dn[e>>24&255]+"-"+dn[t&63|128]+dn[t>>8&255]+"-"+dn[t>>16&255]+dn[t>>24&255]+dn[n&255]+dn[n>>8&255]+dn[n>>16&255]+dn[n>>24&255]).toLowerCase()}function xt(i,e,t){return Math.max(e,Math.min(t,i))}function Wy(i,e){return(i%e+e)%e}function Eh(i,e,t){return(1-t)*i+t*e}function uo(i,e){switch(e.constructor){case Float32Array:return i;case Uint32Array:return i/4294967295;case Uint16Array:return i/65535;case Uint8Array:return i/255;case Int32Array:return Math.max(i/2147483647,-1);case Int16Array:return Math.max(i/32767,-1);case Int8Array:return Math.max(i/127,-1);default:throw new Error("Invalid component type.")}}function Tn(i,e){switch(e.constructor){case Float32Array:return i;case Uint32Array:return Math.round(i*4294967295);case Uint16Array:return Math.round(i*65535);case Uint8Array:return Math.round(i*255);case Int32Array:return Math.round(i*2147483647);case Int16Array:return Math.round(i*32767);case Int8Array:return Math.round(i*127);default:throw new Error("Invalid component type.")}}var ft=class i{constructor(e=0,t=0){i.prototype.isVector2=!0,this.x=e,this.y=t}get width(){return this.x}set width(e){this.x=e}get height(){return this.y}set height(e){this.y=e}set(e,t){return this.x=e,this.y=t,this}setScalar(e){return this.x=e,this.y=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y)}copy(e){return this.x=e.x,this.y=e.y,this}add(e){return this.x+=e.x,this.y+=e.y,this}addScalar(e){return this.x+=e,this.y+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this}subScalar(e){return this.x-=e,this.y-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this}multiply(e){return this.x*=e.x,this.y*=e.y,this}multiplyScalar(e){return this.x*=e,this.y*=e,this}divide(e){return this.x/=e.x,this.y/=e.y,this}divideScalar(e){return this.multiplyScalar(1/e)}applyMatrix3(e){let t=this.x,n=this.y,r=e.elements;return this.x=r[0]*t+r[3]*n+r[6],this.y=r[1]*t+r[4]*n+r[7],this}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this}clamp(e,t){return this.x=xt(this.x,e.x,t.x),this.y=xt(this.y,e.y,t.y),this}clampScalar(e,t){return this.x=xt(this.x,e,t),this.y=xt(this.y,e,t),this}clampLength(e,t){let n=this.length();return this.divideScalar(n||1).multiplyScalar(xt(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this}negate(){return this.x=-this.x,this.y=-this.y,this}dot(e){return this.x*e.x+this.y*e.y}cross(e){return this.x*e.y-this.y*e.x}lengthSq(){return this.x*this.x+this.y*this.y}length(){return Math.sqrt(this.x*this.x+this.y*this.y)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)}normalize(){return this.divideScalar(this.length()||1)}angle(){return Math.atan2(-this.y,-this.x)+Math.PI}angleTo(e){let t=Math.sqrt(this.lengthSq()*e.lengthSq());if(t===0)return Math.PI/2;let n=this.dot(e)/t;return Math.acos(xt(n,-1,1))}distanceTo(e){return Math.sqrt(this.distanceToSquared(e))}distanceToSquared(e){let t=this.x-e.x,n=this.y-e.y;return t*t+n*n}manhattanDistanceTo(e){return Math.abs(this.x-e.x)+Math.abs(this.y-e.y)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this}equals(e){return e.x===this.x&&e.y===this.y}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this}rotateAround(e,t){let n=Math.cos(t),r=Math.sin(t),o=this.x-e.x,c=this.y-e.y;return this.x=o*n-c*r+e.x,this.y=o*r+c*n+e.y,this}random(){return this.x=Math.random(),this.y=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y}},Jn=class{constructor(e=0,t=0,n=0,r=1){this.isQuaternion=!0,this._x=e,this._y=t,this._z=n,this._w=r}static slerpFlat(e,t,n,r,o,c,l){let u=n[r+0],h=n[r+1],p=n[r+2],d=n[r+3],m=o[c+0],g=o[c+1],x=o[c+2],b=o[c+3];if(l===0){e[t+0]=u,e[t+1]=h,e[t+2]=p,e[t+3]=d;return}if(l===1){e[t+0]=m,e[t+1]=g,e[t+2]=x,e[t+3]=b;return}if(d!==b||u!==m||h!==g||p!==x){let y=1-l,v=u*m+h*g+p*x+d*b,T=v>=0?1:-1,E=1-v*v;if(E>Number.EPSILON){let P=Math.sqrt(E),C=Math.atan2(P,v*T);y=Math.sin(y*C)/P,l=Math.sin(l*C)/P}let M=l*T;if(u=u*y+m*M,h=h*y+g*M,p=p*y+x*M,d=d*y+b*M,y===1-l){let P=1/Math.sqrt(u*u+h*h+p*p+d*d);u*=P,h*=P,p*=P,d*=P}}e[t]=u,e[t+1]=h,e[t+2]=p,e[t+3]=d}static multiplyQuaternionsFlat(e,t,n,r,o,c){let l=n[r],u=n[r+1],h=n[r+2],p=n[r+3],d=o[c],m=o[c+1],g=o[c+2],x=o[c+3];return e[t]=l*x+p*d+u*g-h*m,e[t+1]=u*x+p*m+h*d-l*g,e[t+2]=h*x+p*g+l*m-u*d,e[t+3]=p*x-l*d-u*m-h*g,e}get x(){return this._x}set x(e){this._x=e,this._onChangeCallback()}get y(){return this._y}set y(e){this._y=e,this._onChangeCallback()}get z(){return this._z}set z(e){this._z=e,this._onChangeCallback()}get w(){return this._w}set w(e){this._w=e,this._onChangeCallback()}set(e,t,n,r){return this._x=e,this._y=t,this._z=n,this._w=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._w)}copy(e){return this._x=e.x,this._y=e.y,this._z=e.z,this._w=e.w,this._onChangeCallback(),this}setFromEuler(e,t=!0){let n=e._x,r=e._y,o=e._z,c=e._order,l=Math.cos,u=Math.sin,h=l(n/2),p=l(r/2),d=l(o/2),m=u(n/2),g=u(r/2),x=u(o/2);switch(c){case"XYZ":this._x=m*p*d+h*g*x,this._y=h*g*d-m*p*x,this._z=h*p*x+m*g*d,this._w=h*p*d-m*g*x;break;case"YXZ":this._x=m*p*d+h*g*x,this._y=h*g*d-m*p*x,this._z=h*p*x-m*g*d,this._w=h*p*d+m*g*x;break;case"ZXY":this._x=m*p*d-h*g*x,this._y=h*g*d+m*p*x,this._z=h*p*x+m*g*d,this._w=h*p*d-m*g*x;break;case"ZYX":this._x=m*p*d-h*g*x,this._y=h*g*d+m*p*x,this._z=h*p*x-m*g*d,this._w=h*p*d+m*g*x;break;case"YZX":this._x=m*p*d+h*g*x,this._y=h*g*d+m*p*x,this._z=h*p*x-m*g*d,this._w=h*p*d-m*g*x;break;case"XZY":this._x=m*p*d-h*g*x,this._y=h*g*d-m*p*x,this._z=h*p*x+m*g*d,this._w=h*p*d+m*g*x;break;default:console.warn("THREE.Quaternion: .setFromEuler() encountered an unknown order: "+c)}return t===!0&&this._onChangeCallback(),this}setFromAxisAngle(e,t){let n=t/2,r=Math.sin(n);return this._x=e.x*r,this._y=e.y*r,this._z=e.z*r,this._w=Math.cos(n),this._onChangeCallback(),this}setFromRotationMatrix(e){let t=e.elements,n=t[0],r=t[4],o=t[8],c=t[1],l=t[5],u=t[9],h=t[2],p=t[6],d=t[10],m=n+l+d;if(m>0){let g=.5/Math.sqrt(m+1);this._w=.25/g,this._x=(p-u)*g,this._y=(o-h)*g,this._z=(c-r)*g}else if(n>l&&n>d){let g=2*Math.sqrt(1+n-l-d);this._w=(p-u)/g,this._x=.25*g,this._y=(r+c)/g,this._z=(o+h)/g}else if(l>d){let g=2*Math.sqrt(1+l-n-d);this._w=(o-h)/g,this._x=(r+c)/g,this._y=.25*g,this._z=(u+p)/g}else{let g=2*Math.sqrt(1+d-n-l);this._w=(c-r)/g,this._x=(o+h)/g,this._y=(u+p)/g,this._z=.25*g}return this._onChangeCallback(),this}setFromUnitVectors(e,t){let n=e.dot(t)+1;return n<1e-8?(n=0,Math.abs(e.x)>Math.abs(e.z)?(this._x=-e.y,this._y=e.x,this._z=0,this._w=n):(this._x=0,this._y=-e.z,this._z=e.y,this._w=n)):(this._x=e.y*t.z-e.z*t.y,this._y=e.z*t.x-e.x*t.z,this._z=e.x*t.y-e.y*t.x,this._w=n),this.normalize()}angleTo(e){return 2*Math.acos(Math.abs(xt(this.dot(e),-1,1)))}rotateTowards(e,t){let n=this.angleTo(e);if(n===0)return this;let r=Math.min(1,t/n);return this.slerp(e,r),this}identity(){return this.set(0,0,0,1)}invert(){return this.conjugate()}conjugate(){return this._x*=-1,this._y*=-1,this._z*=-1,this._onChangeCallback(),this}dot(e){return this._x*e._x+this._y*e._y+this._z*e._z+this._w*e._w}lengthSq(){return this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w}length(){return Math.sqrt(this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w)}normalize(){let e=this.length();return e===0?(this._x=0,this._y=0,this._z=0,this._w=1):(e=1/e,this._x=this._x*e,this._y=this._y*e,this._z=this._z*e,this._w=this._w*e),this._onChangeCallback(),this}multiply(e){return this.multiplyQuaternions(this,e)}premultiply(e){return this.multiplyQuaternions(e,this)}multiplyQuaternions(e,t){let n=e._x,r=e._y,o=e._z,c=e._w,l=t._x,u=t._y,h=t._z,p=t._w;return this._x=n*p+c*l+r*h-o*u,this._y=r*p+c*u+o*l-n*h,this._z=o*p+c*h+n*u-r*l,this._w=c*p-n*l-r*u-o*h,this._onChangeCallback(),this}slerp(e,t){if(t===0)return this;if(t===1)return this.copy(e);let n=this._x,r=this._y,o=this._z,c=this._w,l=c*e._w+n*e._x+r*e._y+o*e._z;if(l<0?(this._w=-e._w,this._x=-e._x,this._y=-e._y,this._z=-e._z,l=-l):this.copy(e),l>=1)return this._w=c,this._x=n,this._y=r,this._z=o,this;let u=1-l*l;if(u<=Number.EPSILON){let g=1-t;return this._w=g*c+t*this._w,this._x=g*n+t*this._x,this._y=g*r+t*this._y,this._z=g*o+t*this._z,this.normalize(),this}let h=Math.sqrt(u),p=Math.atan2(h,l),d=Math.sin((1-t)*p)/h,m=Math.sin(t*p)/h;return this._w=c*d+this._w*m,this._x=n*d+this._x*m,this._y=r*d+this._y*m,this._z=o*d+this._z*m,this._onChangeCallback(),this}slerpQuaternions(e,t,n){return this.copy(e).slerp(t,n)}random(){let e=2*Math.PI*Math.random(),t=2*Math.PI*Math.random(),n=Math.random(),r=Math.sqrt(1-n),o=Math.sqrt(n);return this.set(r*Math.sin(e),r*Math.cos(e),o*Math.sin(t),o*Math.cos(t))}equals(e){return e._x===this._x&&e._y===this._y&&e._z===this._z&&e._w===this._w}fromArray(e,t=0){return this._x=e[t],this._y=e[t+1],this._z=e[t+2],this._w=e[t+3],this._onChangeCallback(),this}toArray(e=[],t=0){return e[t]=this._x,e[t+1]=this._y,e[t+2]=this._z,e[t+3]=this._w,e}fromBufferAttribute(e,t){return this._x=e.getX(t),this._y=e.getY(t),this._z=e.getZ(t),this._w=e.getW(t),this._onChangeCallback(),this}toJSON(){return this.toArray()}_onChange(e){return this._onChangeCallback=e,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._w}},j=class i{constructor(e=0,t=0,n=0){i.prototype.isVector3=!0,this.x=e,this.y=t,this.z=n}set(e,t,n){return n===void 0&&(n=this.z),this.x=e,this.y=t,this.z=n,this}setScalar(e){return this.x=e,this.y=e,this.z=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setZ(e){return this.z=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;case 2:this.z=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;case 2:return this.z;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y,this.z)}copy(e){return this.x=e.x,this.y=e.y,this.z=e.z,this}add(e){return this.x+=e.x,this.y+=e.y,this.z+=e.z,this}addScalar(e){return this.x+=e,this.y+=e,this.z+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this.z=e.z+t.z,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this.z+=e.z*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this.z-=e.z,this}subScalar(e){return this.x-=e,this.y-=e,this.z-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this.z=e.z-t.z,this}multiply(e){return this.x*=e.x,this.y*=e.y,this.z*=e.z,this}multiplyScalar(e){return this.x*=e,this.y*=e,this.z*=e,this}multiplyVectors(e,t){return this.x=e.x*t.x,this.y=e.y*t.y,this.z=e.z*t.z,this}applyEuler(e){return this.applyQuaternion(Fd.setFromEuler(e))}applyAxisAngle(e,t){return this.applyQuaternion(Fd.setFromAxisAngle(e,t))}applyMatrix3(e){let t=this.x,n=this.y,r=this.z,o=e.elements;return this.x=o[0]*t+o[3]*n+o[6]*r,this.y=o[1]*t+o[4]*n+o[7]*r,this.z=o[2]*t+o[5]*n+o[8]*r,this}applyNormalMatrix(e){return this.applyMatrix3(e).normalize()}applyMatrix4(e){let t=this.x,n=this.y,r=this.z,o=e.elements,c=1/(o[3]*t+o[7]*n+o[11]*r+o[15]);return this.x=(o[0]*t+o[4]*n+o[8]*r+o[12])*c,this.y=(o[1]*t+o[5]*n+o[9]*r+o[13])*c,this.z=(o[2]*t+o[6]*n+o[10]*r+o[14])*c,this}applyQuaternion(e){let t=this.x,n=this.y,r=this.z,o=e.x,c=e.y,l=e.z,u=e.w,h=2*(c*r-l*n),p=2*(l*t-o*r),d=2*(o*n-c*t);return this.x=t+u*h+c*d-l*p,this.y=n+u*p+l*h-o*d,this.z=r+u*d+o*p-c*h,this}project(e){return this.applyMatrix4(e.matrixWorldInverse).applyMatrix4(e.projectionMatrix)}unproject(e){return this.applyMatrix4(e.projectionMatrixInverse).applyMatrix4(e.matrixWorld)}transformDirection(e){let t=this.x,n=this.y,r=this.z,o=e.elements;return this.x=o[0]*t+o[4]*n+o[8]*r,this.y=o[1]*t+o[5]*n+o[9]*r,this.z=o[2]*t+o[6]*n+o[10]*r,this.normalize()}divide(e){return this.x/=e.x,this.y/=e.y,this.z/=e.z,this}divideScalar(e){return this.multiplyScalar(1/e)}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this.z=Math.min(this.z,e.z),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this.z=Math.max(this.z,e.z),this}clamp(e,t){return this.x=xt(this.x,e.x,t.x),this.y=xt(this.y,e.y,t.y),this.z=xt(this.z,e.z,t.z),this}clampScalar(e,t){return this.x=xt(this.x,e,t),this.y=xt(this.y,e,t),this.z=xt(this.z,e,t),this}clampLength(e,t){let n=this.length();return this.divideScalar(n||1).multiplyScalar(xt(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this}dot(e){return this.x*e.x+this.y*e.y+this.z*e.z}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)}normalize(){return this.divideScalar(this.length()||1)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this.z+=(e.z-this.z)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this.z=e.z+(t.z-e.z)*n,this}cross(e){return this.crossVectors(this,e)}crossVectors(e,t){let n=e.x,r=e.y,o=e.z,c=t.x,l=t.y,u=t.z;return this.x=r*u-o*l,this.y=o*c-n*u,this.z=n*l-r*c,this}projectOnVector(e){let t=e.lengthSq();if(t===0)return this.set(0,0,0);let n=e.dot(this)/t;return this.copy(e).multiplyScalar(n)}projectOnPlane(e){return Th.copy(this).projectOnVector(e),this.sub(Th)}reflect(e){return this.sub(Th.copy(e).multiplyScalar(2*this.dot(e)))}angleTo(e){let t=Math.sqrt(this.lengthSq()*e.lengthSq());if(t===0)return Math.PI/2;let n=this.dot(e)/t;return Math.acos(xt(n,-1,1))}distanceTo(e){return Math.sqrt(this.distanceToSquared(e))}distanceToSquared(e){let t=this.x-e.x,n=this.y-e.y,r=this.z-e.z;return t*t+n*n+r*r}manhattanDistanceTo(e){return Math.abs(this.x-e.x)+Math.abs(this.y-e.y)+Math.abs(this.z-e.z)}setFromSpherical(e){return this.setFromSphericalCoords(e.radius,e.phi,e.theta)}setFromSphericalCoords(e,t,n){let r=Math.sin(t)*e;return this.x=r*Math.sin(n),this.y=Math.cos(t)*e,this.z=r*Math.cos(n),this}setFromCylindrical(e){return this.setFromCylindricalCoords(e.radius,e.theta,e.y)}setFromCylindricalCoords(e,t,n){return this.x=e*Math.sin(t),this.y=n,this.z=e*Math.cos(t),this}setFromMatrixPosition(e){let t=e.elements;return this.x=t[12],this.y=t[13],this.z=t[14],this}setFromMatrixScale(e){let t=this.setFromMatrixColumn(e,0).length(),n=this.setFromMatrixColumn(e,1).length(),r=this.setFromMatrixColumn(e,2).length();return this.x=t,this.y=n,this.z=r,this}setFromMatrixColumn(e,t){return this.fromArray(e.elements,t*4)}setFromMatrix3Column(e,t){return this.fromArray(e.elements,t*3)}setFromEuler(e){return this.x=e._x,this.y=e._y,this.z=e._z,this}setFromColor(e){return this.x=e.r,this.y=e.g,this.z=e.b,this}equals(e){return e.x===this.x&&e.y===this.y&&e.z===this.z}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this.z=e[t+2],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e[t+2]=this.z,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this.z=e.getZ(t),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this}randomDirection(){let e=Math.random()*Math.PI*2,t=Math.random()*2-1,n=Math.sqrt(1-t*t);return this.x=n*Math.cos(e),this.y=t,this.z=n*Math.sin(e),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z}},Th=new j,Fd=new Jn,ut=class i{constructor(e,t,n,r,o,c,l,u,h){i.prototype.isMatrix3=!0,this.elements=[1,0,0,0,1,0,0,0,1],e!==void 0&&this.set(e,t,n,r,o,c,l,u,h)}set(e,t,n,r,o,c,l,u,h){let p=this.elements;return p[0]=e,p[1]=r,p[2]=l,p[3]=t,p[4]=o,p[5]=u,p[6]=n,p[7]=c,p[8]=h,this}identity(){return this.set(1,0,0,0,1,0,0,0,1),this}copy(e){let t=this.elements,n=e.elements;return t[0]=n[0],t[1]=n[1],t[2]=n[2],t[3]=n[3],t[4]=n[4],t[5]=n[5],t[6]=n[6],t[7]=n[7],t[8]=n[8],this}extractBasis(e,t,n){return e.setFromMatrix3Column(this,0),t.setFromMatrix3Column(this,1),n.setFromMatrix3Column(this,2),this}setFromMatrix4(e){let t=e.elements;return this.set(t[0],t[4],t[8],t[1],t[5],t[9],t[2],t[6],t[10]),this}multiply(e){return this.multiplyMatrices(this,e)}premultiply(e){return this.multiplyMatrices(e,this)}multiplyMatrices(e,t){let n=e.elements,r=t.elements,o=this.elements,c=n[0],l=n[3],u=n[6],h=n[1],p=n[4],d=n[7],m=n[2],g=n[5],x=n[8],b=r[0],y=r[3],v=r[6],T=r[1],E=r[4],M=r[7],P=r[2],C=r[5],O=r[8];return o[0]=c*b+l*T+u*P,o[3]=c*y+l*E+u*C,o[6]=c*v+l*M+u*O,o[1]=h*b+p*T+d*P,o[4]=h*y+p*E+d*C,o[7]=h*v+p*M+d*O,o[2]=m*b+g*T+x*P,o[5]=m*y+g*E+x*C,o[8]=m*v+g*M+x*O,this}multiplyScalar(e){let t=this.elements;return t[0]*=e,t[3]*=e,t[6]*=e,t[1]*=e,t[4]*=e,t[7]*=e,t[2]*=e,t[5]*=e,t[8]*=e,this}determinant(){let e=this.elements,t=e[0],n=e[1],r=e[2],o=e[3],c=e[4],l=e[5],u=e[6],h=e[7],p=e[8];return t*c*p-t*l*h-n*o*p+n*l*u+r*o*h-r*c*u}invert(){let e=this.elements,t=e[0],n=e[1],r=e[2],o=e[3],c=e[4],l=e[5],u=e[6],h=e[7],p=e[8],d=p*c-l*h,m=l*u-p*o,g=h*o-c*u,x=t*d+n*m+r*g;if(x===0)return this.set(0,0,0,0,0,0,0,0,0);let b=1/x;return e[0]=d*b,e[1]=(r*h-p*n)*b,e[2]=(l*n-r*c)*b,e[3]=m*b,e[4]=(p*t-r*u)*b,e[5]=(r*o-l*t)*b,e[6]=g*b,e[7]=(n*u-h*t)*b,e[8]=(c*t-n*o)*b,this}transpose(){let e,t=this.elements;return e=t[1],t[1]=t[3],t[3]=e,e=t[2],t[2]=t[6],t[6]=e,e=t[5],t[5]=t[7],t[7]=e,this}getNormalMatrix(e){return this.setFromMatrix4(e).invert().transpose()}transposeIntoArray(e){let t=this.elements;return e[0]=t[0],e[1]=t[3],e[2]=t[6],e[3]=t[1],e[4]=t[4],e[5]=t[7],e[6]=t[2],e[7]=t[5],e[8]=t[8],this}setUvTransform(e,t,n,r,o,c,l){let u=Math.cos(o),h=Math.sin(o);return this.set(n*u,n*h,-n*(u*c+h*l)+c+e,-r*h,r*u,-r*(-h*c+u*l)+l+t,0,0,1),this}scale(e,t){return this.premultiply(Ah.makeScale(e,t)),this}rotate(e){return this.premultiply(Ah.makeRotation(-e)),this}translate(e,t){return this.premultiply(Ah.makeTranslation(e,t)),this}makeTranslation(e,t){return e.isVector2?this.set(1,0,e.x,0,1,e.y,0,0,1):this.set(1,0,e,0,1,t,0,0,1),this}makeRotation(e){let t=Math.cos(e),n=Math.sin(e);return this.set(t,-n,0,n,t,0,0,0,1),this}makeScale(e,t){return this.set(e,0,0,0,t,0,0,0,1),this}equals(e){let t=this.elements,n=e.elements;for(let r=0;r<9;r++)if(t[r]!==n[r])return!1;return!0}fromArray(e,t=0){for(let n=0;n<9;n++)this.elements[n]=e[n+t];return this}toArray(e=[],t=0){let n=this.elements;return e[t]=n[0],e[t+1]=n[1],e[t+2]=n[2],e[t+3]=n[3],e[t+4]=n[4],e[t+5]=n[5],e[t+6]=n[6],e[t+7]=n[7],e[t+8]=n[8],e}clone(){return new this.constructor().fromArray(this.elements)}},Ah=new ut;function Tu(i){for(let e=i.length-1;e>=0;--e)if(i[e]>=65535)return!0;return!1}function Mo(i){return document.createElementNS("http://www.w3.org/1999/xhtml",i)}function Wp(){let i=Mo("canvas");return i.style.display="block",i}var Ld={};function Ds(i){i in Ld||(Ld[i]=!0,console.warn(i))}function Xp(i,e,t){return new Promise(function(n,r){function o(){switch(i.clientWaitSync(e,i.SYNC_FLUSH_COMMANDS_BIT,0)){case i.WAIT_FAILED:r();break;case i.TIMEOUT_EXPIRED:setTimeout(o,t);break;default:n()}}setTimeout(o,t)})}var Ud=new ut().set(.4123908,.3575843,.1804808,.212639,.7151687,.0721923,.0193308,.1191948,.9505322),Nd=new ut().set(3.2409699,-1.5373832,-.4986108,-.9692436,1.8759675,.0415551,.0556301,-.203977,1.0569715);function Xy(){let i={enabled:!0,workingColorSpace:Gr,spaces:{},convert:function(r,o,c){return this.enabled===!1||o===c||!o||!c||(this.spaces[o].transfer===Pt&&(r.r=Ji(r.r),r.g=Ji(r.g),r.b=Ji(r.b)),this.spaces[o].primaries!==this.spaces[c].primaries&&(r.applyMatrix3(this.spaces[o].toXYZ),r.applyMatrix3(this.spaces[c].fromXYZ)),this.spaces[c].transfer===Pt&&(r.r=Rs(r.r),r.g=Rs(r.g),r.b=Rs(r.b))),r},workingToColorSpace:function(r,o){return this.convert(r,this.workingColorSpace,o)},colorSpaceToWorking:function(r,o){return this.convert(r,o,this.workingColorSpace)},getPrimaries:function(r){return this.spaces[r].primaries},getTransfer:function(r){return r===tr?So:this.spaces[r].transfer},getToneMappingMode:function(r){return this.spaces[r].outputColorSpaceConfig.toneMappingMode||"standard"},getLuminanceCoefficients:function(r,o=this.workingColorSpace){return r.fromArray(this.spaces[o].luminanceCoefficients)},define:function(r){Object.assign(this.spaces,r)},_getMatrix:function(r,o,c){return r.copy(this.spaces[o].toXYZ).multiply(this.spaces[c].fromXYZ)},_getDrawingBufferColorSpace:function(r){return this.spaces[r].outputColorSpaceConfig.drawingBufferColorSpace},_getUnpackColorSpace:function(r=this.workingColorSpace){return this.spaces[r].workingColorSpaceConfig.unpackColorSpace},fromWorkingColorSpace:function(r,o){return Ds("THREE.ColorManagement: .fromWorkingColorSpace() has been renamed to .workingToColorSpace()."),i.workingToColorSpace(r,o)},toWorkingColorSpace:function(r,o){return Ds("THREE.ColorManagement: .toWorkingColorSpace() has been renamed to .colorSpaceToWorking()."),i.colorSpaceToWorking(r,o)}},e=[.64,.33,.3,.6,.15,.06],t=[.2126,.7152,.0722],n=[.3127,.329];return i.define({[Gr]:{primaries:e,whitePoint:n,transfer:So,toXYZ:Ud,fromXYZ:Nd,luminanceCoefficients:t,workingColorSpaceConfig:{unpackColorSpace:vn},outputColorSpaceConfig:{drawingBufferColorSpace:vn}},[vn]:{primaries:e,whitePoint:n,transfer:Pt,toXYZ:Ud,fromXYZ:Nd,luminanceCoefficients:t,outputColorSpaceConfig:{drawingBufferColorSpace:vn}}}),i}var bt=Xy();function Ji(i){return i<.04045?i*.0773993808:Math.pow(i*.9478672986+.0521327014,2.4)}function Rs(i){return i<.0031308?i*12.92:1.055*Math.pow(i,.41666)-.055}var gs,uc=class{static getDataURL(e,t="image/png"){if(/^data:/i.test(e.src)||typeof HTMLCanvasElement>"u")return e.src;let n;if(e instanceof HTMLCanvasElement)n=e;else{gs===void 0&&(gs=Mo("canvas")),gs.width=e.width,gs.height=e.height;let r=gs.getContext("2d");e instanceof ImageData?r.putImageData(e,0,0):r.drawImage(e,0,0,e.width,e.height),n=gs}return n.toDataURL(t)}static sRGBToLinear(e){if(typeof HTMLImageElement<"u"&&e instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&e instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&e instanceof ImageBitmap){let t=Mo("canvas");t.width=e.width,t.height=e.height;let n=t.getContext("2d");n.drawImage(e,0,0,e.width,e.height);let r=n.getImageData(0,0,e.width,e.height),o=r.data;for(let c=0;c<o.length;c++)o[c]=Ji(o[c]/255)*255;return n.putImageData(r,0,0),t}else if(e.data){let t=e.data.slice(0);for(let n=0;n<t.length;n++)t instanceof Uint8Array||t instanceof Uint8ClampedArray?t[n]=Math.floor(Ji(t[n]/255)*255):t[n]=Ji(t[n]);return{data:t,width:e.width,height:e.height}}else return console.warn("THREE.ImageUtils.sRGBToLinear(): Unsupported image type. No color space conversion applied."),e}},qy=0,Fs=class{constructor(e=null){this.isSource=!0,Object.defineProperty(this,"id",{value:qy++}),this.uuid=Ko(),this.data=e,this.dataReady=!0,this.version=0}getSize(e){let t=this.data;return typeof HTMLVideoElement<"u"&&t instanceof HTMLVideoElement?e.set(t.videoWidth,t.videoHeight,0):t instanceof VideoFrame?e.set(t.displayHeight,t.displayWidth,0):t!==null?e.set(t.width,t.height,t.depth||0):e.set(0,0,0),e}set needsUpdate(e){e===!0&&this.version++}toJSON(e){let t=e===void 0||typeof e=="string";if(!t&&e.images[this.uuid]!==void 0)return e.images[this.uuid];let n={uuid:this.uuid,url:""},r=this.data;if(r!==null){let o;if(Array.isArray(r)){o=[];for(let c=0,l=r.length;c<l;c++)r[c].isDataTexture?o.push(Ch(r[c].image)):o.push(Ch(r[c]))}else o=Ch(r);n.url=o}return t||(e.images[this.uuid]=n),n}};function Ch(i){return typeof HTMLImageElement<"u"&&i instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&i instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&i instanceof ImageBitmap?uc.getDataURL(i):i.data?{data:Array.from(i.data),width:i.width,height:i.height,type:i.data.constructor.name}:(console.warn("THREE.Texture: Unable to serialize Texture."),{})}var $y=0,Rh=new j,xn=class i extends ji{constructor(e=i.DEFAULT_IMAGE,t=i.DEFAULT_MAPPING,n=mr,r=mr,o=Bn,c=Li,l=Rn,u=fi,h=i.DEFAULT_ANISOTROPY,p=tr){super(),this.isTexture=!0,Object.defineProperty(this,"id",{value:$y++}),this.uuid=Ko(),this.name="",this.source=new Fs(e),this.mipmaps=[],this.mapping=t,this.channel=0,this.wrapS=n,this.wrapT=r,this.magFilter=o,this.minFilter=c,this.anisotropy=h,this.format=l,this.internalFormat=null,this.type=u,this.offset=new ft(0,0),this.repeat=new ft(1,1),this.center=new ft(0,0),this.rotation=0,this.matrixAutoUpdate=!0,this.matrix=new ut,this.generateMipmaps=!0,this.premultiplyAlpha=!1,this.flipY=!0,this.unpackAlignment=4,this.colorSpace=p,this.userData={},this.updateRanges=[],this.version=0,this.onUpdate=null,this.renderTarget=null,this.isRenderTargetTexture=!1,this.isArrayTexture=!!(e&&e.depth&&e.depth>1),this.pmremVersion=0}get width(){return this.source.getSize(Rh).x}get height(){return this.source.getSize(Rh).y}get depth(){return this.source.getSize(Rh).z}get image(){return this.source.data}set image(e=null){this.source.data=e}updateMatrix(){this.matrix.setUvTransform(this.offset.x,this.offset.y,this.repeat.x,this.repeat.y,this.rotation,this.center.x,this.center.y)}addUpdateRange(e,t){this.updateRanges.push({start:e,count:t})}clearUpdateRanges(){this.updateRanges.length=0}clone(){return new this.constructor().copy(this)}copy(e){return this.name=e.name,this.source=e.source,this.mipmaps=e.mipmaps.slice(0),this.mapping=e.mapping,this.channel=e.channel,this.wrapS=e.wrapS,this.wrapT=e.wrapT,this.magFilter=e.magFilter,this.minFilter=e.minFilter,this.anisotropy=e.anisotropy,this.format=e.format,this.internalFormat=e.internalFormat,this.type=e.type,this.offset.copy(e.offset),this.repeat.copy(e.repeat),this.center.copy(e.center),this.rotation=e.rotation,this.matrixAutoUpdate=e.matrixAutoUpdate,this.matrix.copy(e.matrix),this.generateMipmaps=e.generateMipmaps,this.premultiplyAlpha=e.premultiplyAlpha,this.flipY=e.flipY,this.unpackAlignment=e.unpackAlignment,this.colorSpace=e.colorSpace,this.renderTarget=e.renderTarget,this.isRenderTargetTexture=e.isRenderTargetTexture,this.isArrayTexture=e.isArrayTexture,this.userData=JSON.parse(JSON.stringify(e.userData)),this.needsUpdate=!0,this}setValues(e){for(let t in e){let n=e[t];if(n===void 0){console.warn(`THREE.Texture.setValues(): parameter '${t}' has value of undefined.`);continue}let r=this[t];if(r===void 0){console.warn(`THREE.Texture.setValues(): property '${t}' does not exist.`);continue}r&&n&&r.isVector2&&n.isVector2||r&&n&&r.isVector3&&n.isVector3||r&&n&&r.isMatrix3&&n.isMatrix3?r.copy(n):this[t]=n}}toJSON(e){let t=e===void 0||typeof e=="string";if(!t&&e.textures[this.uuid]!==void 0)return e.textures[this.uuid];let n={metadata:{version:4.7,type:"Texture",generator:"Texture.toJSON"},uuid:this.uuid,name:this.name,image:this.source.toJSON(e).uuid,mapping:this.mapping,channel:this.channel,repeat:[this.repeat.x,this.repeat.y],offset:[this.offset.x,this.offset.y],center:[this.center.x,this.center.y],rotation:this.rotation,wrap:[this.wrapS,this.wrapT],format:this.format,internalFormat:this.internalFormat,type:this.type,colorSpace:this.colorSpace,minFilter:this.minFilter,magFilter:this.magFilter,anisotropy:this.anisotropy,flipY:this.flipY,generateMipmaps:this.generateMipmaps,premultiplyAlpha:this.premultiplyAlpha,unpackAlignment:this.unpackAlignment};return Object.keys(this.userData).length>0&&(n.userData=this.userData),t||(e.textures[this.uuid]=n),n}dispose(){this.dispatchEvent({type:"dispose"})}transformUv(e){if(this.mapping!==gu)return e;if(e.applyMatrix3(this.matrix),e.x<0||e.x>1)switch(this.wrapS){case Ps:e.x=e.x-Math.floor(e.x);break;case mr:e.x=e.x<0?0:1;break;case cc:Math.abs(Math.floor(e.x)%2)===1?e.x=Math.ceil(e.x)-e.x:e.x=e.x-Math.floor(e.x);break}if(e.y<0||e.y>1)switch(this.wrapT){case Ps:e.y=e.y-Math.floor(e.y);break;case mr:e.y=e.y<0?0:1;break;case cc:Math.abs(Math.floor(e.y)%2)===1?e.y=Math.ceil(e.y)-e.y:e.y=e.y-Math.floor(e.y);break}return this.flipY&&(e.y=1-e.y),e}set needsUpdate(e){e===!0&&(this.version++,this.source.needsUpdate=!0)}set needsPMREMUpdate(e){e===!0&&this.pmremVersion++}};xn.DEFAULT_IMAGE=null;xn.DEFAULT_MAPPING=gu;xn.DEFAULT_ANISOTROPY=1;var Rt=class i{constructor(e=0,t=0,n=0,r=1){i.prototype.isVector4=!0,this.x=e,this.y=t,this.z=n,this.w=r}get width(){return this.z}set width(e){this.z=e}get height(){return this.w}set height(e){this.w=e}set(e,t,n,r){return this.x=e,this.y=t,this.z=n,this.w=r,this}setScalar(e){return this.x=e,this.y=e,this.z=e,this.w=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setZ(e){return this.z=e,this}setW(e){return this.w=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;case 2:this.z=t;break;case 3:this.w=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;case 2:return this.z;case 3:return this.w;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y,this.z,this.w)}copy(e){return this.x=e.x,this.y=e.y,this.z=e.z,this.w=e.w!==void 0?e.w:1,this}add(e){return this.x+=e.x,this.y+=e.y,this.z+=e.z,this.w+=e.w,this}addScalar(e){return this.x+=e,this.y+=e,this.z+=e,this.w+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this.z=e.z+t.z,this.w=e.w+t.w,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this.z+=e.z*t,this.w+=e.w*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this.z-=e.z,this.w-=e.w,this}subScalar(e){return this.x-=e,this.y-=e,this.z-=e,this.w-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this.z=e.z-t.z,this.w=e.w-t.w,this}multiply(e){return this.x*=e.x,this.y*=e.y,this.z*=e.z,this.w*=e.w,this}multiplyScalar(e){return this.x*=e,this.y*=e,this.z*=e,this.w*=e,this}applyMatrix4(e){let t=this.x,n=this.y,r=this.z,o=this.w,c=e.elements;return this.x=c[0]*t+c[4]*n+c[8]*r+c[12]*o,this.y=c[1]*t+c[5]*n+c[9]*r+c[13]*o,this.z=c[2]*t+c[6]*n+c[10]*r+c[14]*o,this.w=c[3]*t+c[7]*n+c[11]*r+c[15]*o,this}divide(e){return this.x/=e.x,this.y/=e.y,this.z/=e.z,this.w/=e.w,this}divideScalar(e){return this.multiplyScalar(1/e)}setAxisAngleFromQuaternion(e){this.w=2*Math.acos(e.w);let t=Math.sqrt(1-e.w*e.w);return t<1e-4?(this.x=1,this.y=0,this.z=0):(this.x=e.x/t,this.y=e.y/t,this.z=e.z/t),this}setAxisAngleFromRotationMatrix(e){let t,n,r,o,u=e.elements,h=u[0],p=u[4],d=u[8],m=u[1],g=u[5],x=u[9],b=u[2],y=u[6],v=u[10];if(Math.abs(p-m)<.01&&Math.abs(d-b)<.01&&Math.abs(x-y)<.01){if(Math.abs(p+m)<.1&&Math.abs(d+b)<.1&&Math.abs(x+y)<.1&&Math.abs(h+g+v-3)<.1)return this.set(1,0,0,0),this;t=Math.PI;let E=(h+1)/2,M=(g+1)/2,P=(v+1)/2,C=(p+m)/4,O=(d+b)/4,F=(x+y)/4;return E>M&&E>P?E<.01?(n=0,r=.707106781,o=.707106781):(n=Math.sqrt(E),r=C/n,o=O/n):M>P?M<.01?(n=.707106781,r=0,o=.707106781):(r=Math.sqrt(M),n=C/r,o=F/r):P<.01?(n=.707106781,r=.707106781,o=0):(o=Math.sqrt(P),n=O/o,r=F/o),this.set(n,r,o,t),this}let T=Math.sqrt((y-x)*(y-x)+(d-b)*(d-b)+(m-p)*(m-p));return Math.abs(T)<.001&&(T=1),this.x=(y-x)/T,this.y=(d-b)/T,this.z=(m-p)/T,this.w=Math.acos((h+g+v-1)/2),this}setFromMatrixPosition(e){let t=e.elements;return this.x=t[12],this.y=t[13],this.z=t[14],this.w=t[15],this}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this.z=Math.min(this.z,e.z),this.w=Math.min(this.w,e.w),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this.z=Math.max(this.z,e.z),this.w=Math.max(this.w,e.w),this}clamp(e,t){return this.x=xt(this.x,e.x,t.x),this.y=xt(this.y,e.y,t.y),this.z=xt(this.z,e.z,t.z),this.w=xt(this.w,e.w,t.w),this}clampScalar(e,t){return this.x=xt(this.x,e,t),this.y=xt(this.y,e,t),this.z=xt(this.z,e,t),this.w=xt(this.w,e,t),this}clampLength(e,t){let n=this.length();return this.divideScalar(n||1).multiplyScalar(xt(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this.w=Math.floor(this.w),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this.w=Math.ceil(this.w),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this.w=Math.round(this.w),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this.w=Math.trunc(this.w),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this.w=-this.w,this}dot(e){return this.x*e.x+this.y*e.y+this.z*e.z+this.w*e.w}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)+Math.abs(this.w)}normalize(){return this.divideScalar(this.length()||1)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this.z+=(e.z-this.z)*t,this.w+=(e.w-this.w)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this.z=e.z+(t.z-e.z)*n,this.w=e.w+(t.w-e.w)*n,this}equals(e){return e.x===this.x&&e.y===this.y&&e.z===this.z&&e.w===this.w}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this.z=e[t+2],this.w=e[t+3],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e[t+2]=this.z,e[t+3]=this.w,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this.z=e.getZ(t),this.w=e.getW(t),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this.w=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z,yield this.w}},fc=class extends ji{constructor(e=1,t=1,n={}){super(),n=Object.assign({generateMipmaps:!1,internalFormat:null,minFilter:Bn,depthBuffer:!0,stencilBuffer:!1,resolveDepthBuffer:!0,resolveStencilBuffer:!0,depthTexture:null,samples:0,count:1,depth:1,multiview:!1},n),this.isRenderTarget=!0,this.width=e,this.height=t,this.depth=n.depth,this.scissor=new Rt(0,0,e,t),this.scissorTest=!1,this.viewport=new Rt(0,0,e,t);let r={width:e,height:t,depth:n.depth},o=new xn(r);this.textures=[];let c=n.count;for(let l=0;l<c;l++)this.textures[l]=o.clone(),this.textures[l].isRenderTargetTexture=!0,this.textures[l].renderTarget=this;this._setTextureOptions(n),this.depthBuffer=n.depthBuffer,this.stencilBuffer=n.stencilBuffer,this.resolveDepthBuffer=n.resolveDepthBuffer,this.resolveStencilBuffer=n.resolveStencilBuffer,this._depthTexture=null,this.depthTexture=n.depthTexture,this.samples=n.samples,this.multiview=n.multiview}_setTextureOptions(e={}){let t={minFilter:Bn,generateMipmaps:!1,flipY:!1,internalFormat:null};e.mapping!==void 0&&(t.mapping=e.mapping),e.wrapS!==void 0&&(t.wrapS=e.wrapS),e.wrapT!==void 0&&(t.wrapT=e.wrapT),e.wrapR!==void 0&&(t.wrapR=e.wrapR),e.magFilter!==void 0&&(t.magFilter=e.magFilter),e.minFilter!==void 0&&(t.minFilter=e.minFilter),e.format!==void 0&&(t.format=e.format),e.type!==void 0&&(t.type=e.type),e.anisotropy!==void 0&&(t.anisotropy=e.anisotropy),e.colorSpace!==void 0&&(t.colorSpace=e.colorSpace),e.flipY!==void 0&&(t.flipY=e.flipY),e.generateMipmaps!==void 0&&(t.generateMipmaps=e.generateMipmaps),e.internalFormat!==void 0&&(t.internalFormat=e.internalFormat);for(let n=0;n<this.textures.length;n++)this.textures[n].setValues(t)}get texture(){return this.textures[0]}set texture(e){this.textures[0]=e}set depthTexture(e){this._depthTexture!==null&&(this._depthTexture.renderTarget=null),e!==null&&(e.renderTarget=this),this._depthTexture=e}get depthTexture(){return this._depthTexture}setSize(e,t,n=1){if(this.width!==e||this.height!==t||this.depth!==n){this.width=e,this.height=t,this.depth=n;for(let r=0,o=this.textures.length;r<o;r++)this.textures[r].image.width=e,this.textures[r].image.height=t,this.textures[r].image.depth=n,this.textures[r].isArrayTexture=this.textures[r].image.depth>1;this.dispose()}this.viewport.set(0,0,e,t),this.scissor.set(0,0,e,t)}clone(){return new this.constructor().copy(this)}copy(e){this.width=e.width,this.height=e.height,this.depth=e.depth,this.scissor.copy(e.scissor),this.scissorTest=e.scissorTest,this.viewport.copy(e.viewport),this.textures.length=0;for(let t=0,n=e.textures.length;t<n;t++){this.textures[t]=e.textures[t].clone(),this.textures[t].isRenderTargetTexture=!0,this.textures[t].renderTarget=this;let r=Object.assign({},e.textures[t].image);this.textures[t].source=new Fs(r)}return this.depthBuffer=e.depthBuffer,this.stencilBuffer=e.stencilBuffer,this.resolveDepthBuffer=e.resolveDepthBuffer,this.resolveStencilBuffer=e.resolveStencilBuffer,e.depthTexture!==null&&(this.depthTexture=e.depthTexture.clone()),this.samples=e.samples,this}dispose(){this.dispatchEvent({type:"dispose"})}},Pi=class extends fc{constructor(e=1,t=1,n={}){super(e,t,n),this.isWebGLRenderTarget=!0}},wo=class extends xn{constructor(e=null,t=1,n=1,r=1){super(null),this.isDataArrayTexture=!0,this.image={data:e,width:t,height:n,depth:r},this.magFilter=Cn,this.minFilter=Cn,this.wrapR=mr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1,this.layerUpdates=new Set}addLayerUpdate(e){this.layerUpdates.add(e)}clearLayerUpdates(){this.layerUpdates.clear()}};var dc=class extends xn{constructor(e=null,t=1,n=1,r=1){super(null),this.isData3DTexture=!0,this.image={data:e,width:t,height:n,depth:r},this.magFilter=Cn,this.minFilter=Cn,this.wrapR=mr,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var Ii=class{constructor(e=new j(1/0,1/0,1/0),t=new j(-1/0,-1/0,-1/0)){this.isBox3=!0,this.min=e,this.max=t}set(e,t){return this.min.copy(e),this.max.copy(t),this}setFromArray(e){this.makeEmpty();for(let t=0,n=e.length;t<n;t+=3)this.expandByPoint(ii.fromArray(e,t));return this}setFromBufferAttribute(e){this.makeEmpty();for(let t=0,n=e.count;t<n;t++)this.expandByPoint(ii.fromBufferAttribute(e,t));return this}setFromPoints(e){this.makeEmpty();for(let t=0,n=e.length;t<n;t++)this.expandByPoint(e[t]);return this}setFromCenterAndSize(e,t){let n=ii.copy(t).multiplyScalar(.5);return this.min.copy(e).sub(n),this.max.copy(e).add(n),this}setFromObject(e,t=!1){return this.makeEmpty(),this.expandByObject(e,t)}clone(){return new this.constructor().copy(this)}copy(e){return this.min.copy(e.min),this.max.copy(e.max),this}makeEmpty(){return this.min.x=this.min.y=this.min.z=1/0,this.max.x=this.max.y=this.max.z=-1/0,this}isEmpty(){return this.max.x<this.min.x||this.max.y<this.min.y||this.max.z<this.min.z}getCenter(e){return this.isEmpty()?e.set(0,0,0):e.addVectors(this.min,this.max).multiplyScalar(.5)}getSize(e){return this.isEmpty()?e.set(0,0,0):e.subVectors(this.max,this.min)}expandByPoint(e){return this.min.min(e),this.max.max(e),this}expandByVector(e){return this.min.sub(e),this.max.add(e),this}expandByScalar(e){return this.min.addScalar(-e),this.max.addScalar(e),this}expandByObject(e,t=!1){e.updateWorldMatrix(!1,!1);let n=e.geometry;if(n!==void 0){let o=n.getAttribute("position");if(t===!0&&o!==void 0&&e.isInstancedMesh!==!0)for(let c=0,l=o.count;c<l;c++)e.isMesh===!0?e.getVertexPosition(c,ii):ii.fromBufferAttribute(o,c),ii.applyMatrix4(e.matrixWorld),this.expandByPoint(ii);else e.boundingBox!==void 0?(e.boundingBox===null&&e.computeBoundingBox(),ka.copy(e.boundingBox)):(n.boundingBox===null&&n.computeBoundingBox(),ka.copy(n.boundingBox)),ka.applyMatrix4(e.matrixWorld),this.union(ka)}let r=e.children;for(let o=0,c=r.length;o<c;o++)this.expandByObject(r[o],t);return this}containsPoint(e){return e.x>=this.min.x&&e.x<=this.max.x&&e.y>=this.min.y&&e.y<=this.max.y&&e.z>=this.min.z&&e.z<=this.max.z}containsBox(e){return this.min.x<=e.min.x&&e.max.x<=this.max.x&&this.min.y<=e.min.y&&e.max.y<=this.max.y&&this.min.z<=e.min.z&&e.max.z<=this.max.z}getParameter(e,t){return t.set((e.x-this.min.x)/(this.max.x-this.min.x),(e.y-this.min.y)/(this.max.y-this.min.y),(e.z-this.min.z)/(this.max.z-this.min.z))}intersectsBox(e){return e.max.x>=this.min.x&&e.min.x<=this.max.x&&e.max.y>=this.min.y&&e.min.y<=this.max.y&&e.max.z>=this.min.z&&e.min.z<=this.max.z}intersectsSphere(e){return this.clampPoint(e.center,ii),ii.distanceToSquared(e.center)<=e.radius*e.radius}intersectsPlane(e){let t,n;return e.normal.x>0?(t=e.normal.x*this.min.x,n=e.normal.x*this.max.x):(t=e.normal.x*this.max.x,n=e.normal.x*this.min.x),e.normal.y>0?(t+=e.normal.y*this.min.y,n+=e.normal.y*this.max.y):(t+=e.normal.y*this.max.y,n+=e.normal.y*this.min.y),e.normal.z>0?(t+=e.normal.z*this.min.z,n+=e.normal.z*this.max.z):(t+=e.normal.z*this.max.z,n+=e.normal.z*this.min.z),t<=-e.constant&&n>=-e.constant}intersectsTriangle(e){if(this.isEmpty())return!1;this.getCenter(fo),Ba.subVectors(this.max,fo),_s.subVectors(e.a,fo),vs.subVectors(e.b,fo),ys.subVectors(e.c,fo),cr.subVectors(vs,_s),lr.subVectors(ys,vs),Nr.subVectors(_s,ys);let t=[0,-cr.z,cr.y,0,-lr.z,lr.y,0,-Nr.z,Nr.y,cr.z,0,-cr.x,lr.z,0,-lr.x,Nr.z,0,-Nr.x,-cr.y,cr.x,0,-lr.y,lr.x,0,-Nr.y,Nr.x,0];return!Ph(t,_s,vs,ys,Ba)||(t=[1,0,0,0,1,0,0,0,1],!Ph(t,_s,vs,ys,Ba))?!1:(za.crossVectors(cr,lr),t=[za.x,za.y,za.z],Ph(t,_s,vs,ys,Ba))}clampPoint(e,t){return t.copy(e).clamp(this.min,this.max)}distanceToPoint(e){return this.clampPoint(e,ii).distanceTo(e)}getBoundingSphere(e){return this.isEmpty()?e.makeEmpty():(this.getCenter(e.center),e.radius=this.getSize(ii).length()*.5),e}intersect(e){return this.min.max(e.min),this.max.min(e.max),this.isEmpty()&&this.makeEmpty(),this}union(e){return this.min.min(e.min),this.max.max(e.max),this}applyMatrix4(e){return this.isEmpty()?this:(Xi[0].set(this.min.x,this.min.y,this.min.z).applyMatrix4(e),Xi[1].set(this.min.x,this.min.y,this.max.z).applyMatrix4(e),Xi[2].set(this.min.x,this.max.y,this.min.z).applyMatrix4(e),Xi[3].set(this.min.x,this.max.y,this.max.z).applyMatrix4(e),Xi[4].set(this.max.x,this.min.y,this.min.z).applyMatrix4(e),Xi[5].set(this.max.x,this.min.y,this.max.z).applyMatrix4(e),Xi[6].set(this.max.x,this.max.y,this.min.z).applyMatrix4(e),Xi[7].set(this.max.x,this.max.y,this.max.z).applyMatrix4(e),this.setFromPoints(Xi),this)}translate(e){return this.min.add(e),this.max.add(e),this}equals(e){return e.min.equals(this.min)&&e.max.equals(this.max)}toJSON(){return{min:this.min.toArray(),max:this.max.toArray()}}fromJSON(e){return this.min.fromArray(e.min),this.max.fromArray(e.max),this}},Xi=[new j,new j,new j,new j,new j,new j,new j,new j],ii=new j,ka=new Ii,_s=new j,vs=new j,ys=new j,cr=new j,lr=new j,Nr=new j,fo=new j,Ba=new j,za=new j,Or=new j;function Ph(i,e,t,n,r){for(let o=0,c=i.length-3;o<=c;o+=3){Or.fromArray(i,o);let l=r.x*Math.abs(Or.x)+r.y*Math.abs(Or.y)+r.z*Math.abs(Or.z),u=e.dot(Or),h=t.dot(Or),p=n.dot(Or);if(Math.max(-Math.max(u,h,p),Math.min(u,h,p))>l)return!1}return!0}var Yy=new Ii,po=new j,Ih=new j,Ki=class{constructor(e=new j,t=-1){this.isSphere=!0,this.center=e,this.radius=t}set(e,t){return this.center.copy(e),this.radius=t,this}setFromPoints(e,t){let n=this.center;t!==void 0?n.copy(t):Yy.setFromPoints(e).getCenter(n);let r=0;for(let o=0,c=e.length;o<c;o++)r=Math.max(r,n.distanceToSquared(e[o]));return this.radius=Math.sqrt(r),this}copy(e){return this.center.copy(e.center),this.radius=e.radius,this}isEmpty(){return this.radius<0}makeEmpty(){return this.center.set(0,0,0),this.radius=-1,this}containsPoint(e){return e.distanceToSquared(this.center)<=this.radius*this.radius}distanceToPoint(e){return e.distanceTo(this.center)-this.radius}intersectsSphere(e){let t=this.radius+e.radius;return e.center.distanceToSquared(this.center)<=t*t}intersectsBox(e){return e.intersectsSphere(this)}intersectsPlane(e){return Math.abs(e.distanceToPoint(this.center))<=this.radius}clampPoint(e,t){let n=this.center.distanceToSquared(e);return t.copy(e),n>this.radius*this.radius&&(t.sub(this.center).normalize(),t.multiplyScalar(this.radius).add(this.center)),t}getBoundingBox(e){return this.isEmpty()?(e.makeEmpty(),e):(e.set(this.center,this.center),e.expandByScalar(this.radius),e)}applyMatrix4(e){return this.center.applyMatrix4(e),this.radius=this.radius*e.getMaxScaleOnAxis(),this}translate(e){return this.center.add(e),this}expandByPoint(e){if(this.isEmpty())return this.center.copy(e),this.radius=0,this;po.subVectors(e,this.center);let t=po.lengthSq();if(t>this.radius*this.radius){let n=Math.sqrt(t),r=(n-this.radius)*.5;this.center.addScaledVector(po,r/n),this.radius+=r}return this}union(e){return e.isEmpty()?this:this.isEmpty()?(this.copy(e),this):(this.center.equals(e.center)===!0?this.radius=Math.max(this.radius,e.radius):(Ih.subVectors(e.center,this.center).setLength(e.radius),this.expandByPoint(po.copy(e.center).add(Ih)),this.expandByPoint(po.copy(e.center).sub(Ih))),this)}equals(e){return e.center.equals(this.center)&&e.radius===this.radius}clone(){return new this.constructor().copy(this)}toJSON(){return{radius:this.radius,center:this.center.toArray()}}fromJSON(e){return this.radius=e.radius,this.center.fromArray(e.center),this}},qi=new j,Dh=new j,Va=new j,hr=new j,Fh=new j,Ha=new j,Lh=new j,Eo=class{constructor(e=new j,t=new j(0,0,-1)){this.origin=e,this.direction=t}set(e,t){return this.origin.copy(e),this.direction.copy(t),this}copy(e){return this.origin.copy(e.origin),this.direction.copy(e.direction),this}at(e,t){return t.copy(this.origin).addScaledVector(this.direction,e)}lookAt(e){return this.direction.copy(e).sub(this.origin).normalize(),this}recast(e){return this.origin.copy(this.at(e,qi)),this}closestPointToPoint(e,t){t.subVectors(e,this.origin);let n=t.dot(this.direction);return n<0?t.copy(this.origin):t.copy(this.origin).addScaledVector(this.direction,n)}distanceToPoint(e){return Math.sqrt(this.distanceSqToPoint(e))}distanceSqToPoint(e){let t=qi.subVectors(e,this.origin).dot(this.direction);return t<0?this.origin.distanceToSquared(e):(qi.copy(this.origin).addScaledVector(this.direction,t),qi.distanceToSquared(e))}distanceSqToSegment(e,t,n,r){Dh.copy(e).add(t).multiplyScalar(.5),Va.copy(t).sub(e).normalize(),hr.copy(this.origin).sub(Dh);let o=e.distanceTo(t)*.5,c=-this.direction.dot(Va),l=hr.dot(this.direction),u=-hr.dot(Va),h=hr.lengthSq(),p=Math.abs(1-c*c),d,m,g,x;if(p>0)if(d=c*u-l,m=c*l-u,x=o*p,d>=0)if(m>=-x)if(m<=x){let b=1/p;d*=b,m*=b,g=d*(d+c*m+2*l)+m*(c*d+m+2*u)+h}else m=o,d=Math.max(0,-(c*m+l)),g=-d*d+m*(m+2*u)+h;else m=-o,d=Math.max(0,-(c*m+l)),g=-d*d+m*(m+2*u)+h;else m<=-x?(d=Math.max(0,-(-c*o+l)),m=d>0?-o:Math.min(Math.max(-o,-u),o),g=-d*d+m*(m+2*u)+h):m<=x?(d=0,m=Math.min(Math.max(-o,-u),o),g=m*(m+2*u)+h):(d=Math.max(0,-(c*o+l)),m=d>0?o:Math.min(Math.max(-o,-u),o),g=-d*d+m*(m+2*u)+h);else m=c>0?-o:o,d=Math.max(0,-(c*m+l)),g=-d*d+m*(m+2*u)+h;return n&&n.copy(this.origin).addScaledVector(this.direction,d),r&&r.copy(Dh).addScaledVector(Va,m),g}intersectSphere(e,t){qi.subVectors(e.center,this.origin);let n=qi.dot(this.direction),r=qi.dot(qi)-n*n,o=e.radius*e.radius;if(r>o)return null;let c=Math.sqrt(o-r),l=n-c,u=n+c;return u<0?null:l<0?this.at(u,t):this.at(l,t)}intersectsSphere(e){return e.radius<0?!1:this.distanceSqToPoint(e.center)<=e.radius*e.radius}distanceToPlane(e){let t=e.normal.dot(this.direction);if(t===0)return e.distanceToPoint(this.origin)===0?0:null;let n=-(this.origin.dot(e.normal)+e.constant)/t;return n>=0?n:null}intersectPlane(e,t){let n=this.distanceToPlane(e);return n===null?null:this.at(n,t)}intersectsPlane(e){let t=e.distanceToPoint(this.origin);return t===0||e.normal.dot(this.direction)*t<0}intersectBox(e,t){let n,r,o,c,l,u,h=1/this.direction.x,p=1/this.direction.y,d=1/this.direction.z,m=this.origin;return h>=0?(n=(e.min.x-m.x)*h,r=(e.max.x-m.x)*h):(n=(e.max.x-m.x)*h,r=(e.min.x-m.x)*h),p>=0?(o=(e.min.y-m.y)*p,c=(e.max.y-m.y)*p):(o=(e.max.y-m.y)*p,c=(e.min.y-m.y)*p),n>c||o>r||((o>n||isNaN(n))&&(n=o),(c<r||isNaN(r))&&(r=c),d>=0?(l=(e.min.z-m.z)*d,u=(e.max.z-m.z)*d):(l=(e.max.z-m.z)*d,u=(e.min.z-m.z)*d),n>u||l>r)||((l>n||n!==n)&&(n=l),(u<r||r!==r)&&(r=u),r<0)?null:this.at(n>=0?n:r,t)}intersectsBox(e){return this.intersectBox(e,qi)!==null}intersectTriangle(e,t,n,r,o){Fh.subVectors(t,e),Ha.subVectors(n,e),Lh.crossVectors(Fh,Ha);let c=this.direction.dot(Lh),l;if(c>0){if(r)return null;l=1}else if(c<0)l=-1,c=-c;else return null;hr.subVectors(this.origin,e);let u=l*this.direction.dot(Ha.crossVectors(hr,Ha));if(u<0)return null;let h=l*this.direction.dot(Fh.cross(hr));if(h<0||u+h>c)return null;let p=-l*hr.dot(Lh);return p<0?null:this.at(p/c,o)}applyMatrix4(e){return this.origin.applyMatrix4(e),this.direction.transformDirection(e),this}equals(e){return e.origin.equals(this.origin)&&e.direction.equals(this.direction)}clone(){return new this.constructor().copy(this)}},Dt=class i{constructor(e,t,n,r,o,c,l,u,h,p,d,m,g,x,b,y){i.prototype.isMatrix4=!0,this.elements=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],e!==void 0&&this.set(e,t,n,r,o,c,l,u,h,p,d,m,g,x,b,y)}set(e,t,n,r,o,c,l,u,h,p,d,m,g,x,b,y){let v=this.elements;return v[0]=e,v[4]=t,v[8]=n,v[12]=r,v[1]=o,v[5]=c,v[9]=l,v[13]=u,v[2]=h,v[6]=p,v[10]=d,v[14]=m,v[3]=g,v[7]=x,v[11]=b,v[15]=y,this}identity(){return this.set(1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1),this}clone(){return new i().fromArray(this.elements)}copy(e){let t=this.elements,n=e.elements;return t[0]=n[0],t[1]=n[1],t[2]=n[2],t[3]=n[3],t[4]=n[4],t[5]=n[5],t[6]=n[6],t[7]=n[7],t[8]=n[8],t[9]=n[9],t[10]=n[10],t[11]=n[11],t[12]=n[12],t[13]=n[13],t[14]=n[14],t[15]=n[15],this}copyPosition(e){let t=this.elements,n=e.elements;return t[12]=n[12],t[13]=n[13],t[14]=n[14],this}setFromMatrix3(e){let t=e.elements;return this.set(t[0],t[3],t[6],0,t[1],t[4],t[7],0,t[2],t[5],t[8],0,0,0,0,1),this}extractBasis(e,t,n){return e.setFromMatrixColumn(this,0),t.setFromMatrixColumn(this,1),n.setFromMatrixColumn(this,2),this}makeBasis(e,t,n){return this.set(e.x,t.x,n.x,0,e.y,t.y,n.y,0,e.z,t.z,n.z,0,0,0,0,1),this}extractRotation(e){let t=this.elements,n=e.elements,r=1/xs.setFromMatrixColumn(e,0).length(),o=1/xs.setFromMatrixColumn(e,1).length(),c=1/xs.setFromMatrixColumn(e,2).length();return t[0]=n[0]*r,t[1]=n[1]*r,t[2]=n[2]*r,t[3]=0,t[4]=n[4]*o,t[5]=n[5]*o,t[6]=n[6]*o,t[7]=0,t[8]=n[8]*c,t[9]=n[9]*c,t[10]=n[10]*c,t[11]=0,t[12]=0,t[13]=0,t[14]=0,t[15]=1,this}makeRotationFromEuler(e){let t=this.elements,n=e.x,r=e.y,o=e.z,c=Math.cos(n),l=Math.sin(n),u=Math.cos(r),h=Math.sin(r),p=Math.cos(o),d=Math.sin(o);if(e.order==="XYZ"){let m=c*p,g=c*d,x=l*p,b=l*d;t[0]=u*p,t[4]=-u*d,t[8]=h,t[1]=g+x*h,t[5]=m-b*h,t[9]=-l*u,t[2]=b-m*h,t[6]=x+g*h,t[10]=c*u}else if(e.order==="YXZ"){let m=u*p,g=u*d,x=h*p,b=h*d;t[0]=m+b*l,t[4]=x*l-g,t[8]=c*h,t[1]=c*d,t[5]=c*p,t[9]=-l,t[2]=g*l-x,t[6]=b+m*l,t[10]=c*u}else if(e.order==="ZXY"){let m=u*p,g=u*d,x=h*p,b=h*d;t[0]=m-b*l,t[4]=-c*d,t[8]=x+g*l,t[1]=g+x*l,t[5]=c*p,t[9]=b-m*l,t[2]=-c*h,t[6]=l,t[10]=c*u}else if(e.order==="ZYX"){let m=c*p,g=c*d,x=l*p,b=l*d;t[0]=u*p,t[4]=x*h-g,t[8]=m*h+b,t[1]=u*d,t[5]=b*h+m,t[9]=g*h-x,t[2]=-h,t[6]=l*u,t[10]=c*u}else if(e.order==="YZX"){let m=c*u,g=c*h,x=l*u,b=l*h;t[0]=u*p,t[4]=b-m*d,t[8]=x*d+g,t[1]=d,t[5]=c*p,t[9]=-l*p,t[2]=-h*p,t[6]=g*d+x,t[10]=m-b*d}else if(e.order==="XZY"){let m=c*u,g=c*h,x=l*u,b=l*h;t[0]=u*p,t[4]=-d,t[8]=h*p,t[1]=m*d+b,t[5]=c*p,t[9]=g*d-x,t[2]=x*d-g,t[6]=l*p,t[10]=b*d+m}return t[3]=0,t[7]=0,t[11]=0,t[12]=0,t[13]=0,t[14]=0,t[15]=1,this}makeRotationFromQuaternion(e){return this.compose(Zy,e,Jy)}lookAt(e,t,n){let r=this.elements;return On.subVectors(e,t),On.lengthSq()===0&&(On.z=1),On.normalize(),ur.crossVectors(n,On),ur.lengthSq()===0&&(Math.abs(n.z)===1?On.x+=1e-4:On.z+=1e-4,On.normalize(),ur.crossVectors(n,On)),ur.normalize(),Ga.crossVectors(On,ur),r[0]=ur.x,r[4]=Ga.x,r[8]=On.x,r[1]=ur.y,r[5]=Ga.y,r[9]=On.y,r[2]=ur.z,r[6]=Ga.z,r[10]=On.z,this}multiply(e){return this.multiplyMatrices(this,e)}premultiply(e){return this.multiplyMatrices(e,this)}multiplyMatrices(e,t){let n=e.elements,r=t.elements,o=this.elements,c=n[0],l=n[4],u=n[8],h=n[12],p=n[1],d=n[5],m=n[9],g=n[13],x=n[2],b=n[6],y=n[10],v=n[14],T=n[3],E=n[7],M=n[11],P=n[15],C=r[0],O=r[4],F=r[8],R=r[12],A=r[1],B=r[5],N=r[9],G=r[13],X=r[2],Y=r[6],q=r[10],$=r[14],H=r[3],K=r[7],re=r[11],ge=r[15];return o[0]=c*C+l*A+u*X+h*H,o[4]=c*O+l*B+u*Y+h*K,o[8]=c*F+l*N+u*q+h*re,o[12]=c*R+l*G+u*$+h*ge,o[1]=p*C+d*A+m*X+g*H,o[5]=p*O+d*B+m*Y+g*K,o[9]=p*F+d*N+m*q+g*re,o[13]=p*R+d*G+m*$+g*ge,o[2]=x*C+b*A+y*X+v*H,o[6]=x*O+b*B+y*Y+v*K,o[10]=x*F+b*N+y*q+v*re,o[14]=x*R+b*G+y*$+v*ge,o[3]=T*C+E*A+M*X+P*H,o[7]=T*O+E*B+M*Y+P*K,o[11]=T*F+E*N+M*q+P*re,o[15]=T*R+E*G+M*$+P*ge,this}multiplyScalar(e){let t=this.elements;return t[0]*=e,t[4]*=e,t[8]*=e,t[12]*=e,t[1]*=e,t[5]*=e,t[9]*=e,t[13]*=e,t[2]*=e,t[6]*=e,t[10]*=e,t[14]*=e,t[3]*=e,t[7]*=e,t[11]*=e,t[15]*=e,this}determinant(){let e=this.elements,t=e[0],n=e[4],r=e[8],o=e[12],c=e[1],l=e[5],u=e[9],h=e[13],p=e[2],d=e[6],m=e[10],g=e[14],x=e[3],b=e[7],y=e[11],v=e[15];return x*(+o*u*d-r*h*d-o*l*m+n*h*m+r*l*g-n*u*g)+b*(+t*u*g-t*h*m+o*c*m-r*c*g+r*h*p-o*u*p)+y*(+t*h*d-t*l*g-o*c*d+n*c*g+o*l*p-n*h*p)+v*(-r*l*p-t*u*d+t*l*m+r*c*d-n*c*m+n*u*p)}transpose(){let e=this.elements,t;return t=e[1],e[1]=e[4],e[4]=t,t=e[2],e[2]=e[8],e[8]=t,t=e[6],e[6]=e[9],e[9]=t,t=e[3],e[3]=e[12],e[12]=t,t=e[7],e[7]=e[13],e[13]=t,t=e[11],e[11]=e[14],e[14]=t,this}setPosition(e,t,n){let r=this.elements;return e.isVector3?(r[12]=e.x,r[13]=e.y,r[14]=e.z):(r[12]=e,r[13]=t,r[14]=n),this}invert(){let e=this.elements,t=e[0],n=e[1],r=e[2],o=e[3],c=e[4],l=e[5],u=e[6],h=e[7],p=e[8],d=e[9],m=e[10],g=e[11],x=e[12],b=e[13],y=e[14],v=e[15],T=d*y*h-b*m*h+b*u*g-l*y*g-d*u*v+l*m*v,E=x*m*h-p*y*h-x*u*g+c*y*g+p*u*v-c*m*v,M=p*b*h-x*d*h+x*l*g-c*b*g-p*l*v+c*d*v,P=x*d*u-p*b*u-x*l*m+c*b*m+p*l*y-c*d*y,C=t*T+n*E+r*M+o*P;if(C===0)return this.set(0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0);let O=1/C;return e[0]=T*O,e[1]=(b*m*o-d*y*o-b*r*g+n*y*g+d*r*v-n*m*v)*O,e[2]=(l*y*o-b*u*o+b*r*h-n*y*h-l*r*v+n*u*v)*O,e[3]=(d*u*o-l*m*o-d*r*h+n*m*h+l*r*g-n*u*g)*O,e[4]=E*O,e[5]=(p*y*o-x*m*o+x*r*g-t*y*g-p*r*v+t*m*v)*O,e[6]=(x*u*o-c*y*o-x*r*h+t*y*h+c*r*v-t*u*v)*O,e[7]=(c*m*o-p*u*o+p*r*h-t*m*h-c*r*g+t*u*g)*O,e[8]=M*O,e[9]=(x*d*o-p*b*o-x*n*g+t*b*g+p*n*v-t*d*v)*O,e[10]=(c*b*o-x*l*o+x*n*h-t*b*h-c*n*v+t*l*v)*O,e[11]=(p*l*o-c*d*o-p*n*h+t*d*h+c*n*g-t*l*g)*O,e[12]=P*O,e[13]=(p*b*r-x*d*r+x*n*m-t*b*m-p*n*y+t*d*y)*O,e[14]=(x*l*r-c*b*r-x*n*u+t*b*u+c*n*y-t*l*y)*O,e[15]=(c*d*r-p*l*r+p*n*u-t*d*u-c*n*m+t*l*m)*O,this}scale(e){let t=this.elements,n=e.x,r=e.y,o=e.z;return t[0]*=n,t[4]*=r,t[8]*=o,t[1]*=n,t[5]*=r,t[9]*=o,t[2]*=n,t[6]*=r,t[10]*=o,t[3]*=n,t[7]*=r,t[11]*=o,this}getMaxScaleOnAxis(){let e=this.elements,t=e[0]*e[0]+e[1]*e[1]+e[2]*e[2],n=e[4]*e[4]+e[5]*e[5]+e[6]*e[6],r=e[8]*e[8]+e[9]*e[9]+e[10]*e[10];return Math.sqrt(Math.max(t,n,r))}makeTranslation(e,t,n){return e.isVector3?this.set(1,0,0,e.x,0,1,0,e.y,0,0,1,e.z,0,0,0,1):this.set(1,0,0,e,0,1,0,t,0,0,1,n,0,0,0,1),this}makeRotationX(e){let t=Math.cos(e),n=Math.sin(e);return this.set(1,0,0,0,0,t,-n,0,0,n,t,0,0,0,0,1),this}makeRotationY(e){let t=Math.cos(e),n=Math.sin(e);return this.set(t,0,n,0,0,1,0,0,-n,0,t,0,0,0,0,1),this}makeRotationZ(e){let t=Math.cos(e),n=Math.sin(e);return this.set(t,-n,0,0,n,t,0,0,0,0,1,0,0,0,0,1),this}makeRotationAxis(e,t){let n=Math.cos(t),r=Math.sin(t),o=1-n,c=e.x,l=e.y,u=e.z,h=o*c,p=o*l;return this.set(h*c+n,h*l-r*u,h*u+r*l,0,h*l+r*u,p*l+n,p*u-r*c,0,h*u-r*l,p*u+r*c,o*u*u+n,0,0,0,0,1),this}makeScale(e,t,n){return this.set(e,0,0,0,0,t,0,0,0,0,n,0,0,0,0,1),this}makeShear(e,t,n,r,o,c){return this.set(1,n,o,0,e,1,c,0,t,r,1,0,0,0,0,1),this}compose(e,t,n){let r=this.elements,o=t._x,c=t._y,l=t._z,u=t._w,h=o+o,p=c+c,d=l+l,m=o*h,g=o*p,x=o*d,b=c*p,y=c*d,v=l*d,T=u*h,E=u*p,M=u*d,P=n.x,C=n.y,O=n.z;return r[0]=(1-(b+v))*P,r[1]=(g+M)*P,r[2]=(x-E)*P,r[3]=0,r[4]=(g-M)*C,r[5]=(1-(m+v))*C,r[6]=(y+T)*C,r[7]=0,r[8]=(x+E)*O,r[9]=(y-T)*O,r[10]=(1-(m+b))*O,r[11]=0,r[12]=e.x,r[13]=e.y,r[14]=e.z,r[15]=1,this}decompose(e,t,n){let r=this.elements,o=xs.set(r[0],r[1],r[2]).length(),c=xs.set(r[4],r[5],r[6]).length(),l=xs.set(r[8],r[9],r[10]).length();this.determinant()<0&&(o=-o),e.x=r[12],e.y=r[13],e.z=r[14],ri.copy(this);let h=1/o,p=1/c,d=1/l;return ri.elements[0]*=h,ri.elements[1]*=h,ri.elements[2]*=h,ri.elements[4]*=p,ri.elements[5]*=p,ri.elements[6]*=p,ri.elements[8]*=d,ri.elements[9]*=d,ri.elements[10]*=d,t.setFromRotationMatrix(ri),n.x=o,n.y=c,n.z=l,this}makePerspective(e,t,n,r,o,c,l=oi,u=!1){let h=this.elements,p=2*o/(t-e),d=2*o/(n-r),m=(t+e)/(t-e),g=(n+r)/(n-r),x,b;if(u)x=o/(c-o),b=c*o/(c-o);else if(l===oi)x=-(c+o)/(c-o),b=-2*c*o/(c-o);else if(l===bo)x=-c/(c-o),b=-c*o/(c-o);else throw new Error("THREE.Matrix4.makePerspective(): Invalid coordinate system: "+l);return h[0]=p,h[4]=0,h[8]=m,h[12]=0,h[1]=0,h[5]=d,h[9]=g,h[13]=0,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=-1,h[15]=0,this}makeOrthographic(e,t,n,r,o,c,l=oi,u=!1){let h=this.elements,p=2/(t-e),d=2/(n-r),m=-(t+e)/(t-e),g=-(n+r)/(n-r),x,b;if(u)x=1/(c-o),b=c/(c-o);else if(l===oi)x=-2/(c-o),b=-(c+o)/(c-o);else if(l===bo)x=-1/(c-o),b=-o/(c-o);else throw new Error("THREE.Matrix4.makeOrthographic(): Invalid coordinate system: "+l);return h[0]=p,h[4]=0,h[8]=0,h[12]=m,h[1]=0,h[5]=d,h[9]=0,h[13]=g,h[2]=0,h[6]=0,h[10]=x,h[14]=b,h[3]=0,h[7]=0,h[11]=0,h[15]=1,this}equals(e){let t=this.elements,n=e.elements;for(let r=0;r<16;r++)if(t[r]!==n[r])return!1;return!0}fromArray(e,t=0){for(let n=0;n<16;n++)this.elements[n]=e[n+t];return this}toArray(e=[],t=0){let n=this.elements;return e[t]=n[0],e[t+1]=n[1],e[t+2]=n[2],e[t+3]=n[3],e[t+4]=n[4],e[t+5]=n[5],e[t+6]=n[6],e[t+7]=n[7],e[t+8]=n[8],e[t+9]=n[9],e[t+10]=n[10],e[t+11]=n[11],e[t+12]=n[12],e[t+13]=n[13],e[t+14]=n[14],e[t+15]=n[15],e}},xs=new j,ri=new Dt,Zy=new j(0,0,0),Jy=new j(1,1,1),ur=new j,Ga=new j,On=new j,Od=new Dt,kd=new Jn,Sn=class i{constructor(e=0,t=0,n=0,r=i.DEFAULT_ORDER){this.isEuler=!0,this._x=e,this._y=t,this._z=n,this._order=r}get x(){return this._x}set x(e){this._x=e,this._onChangeCallback()}get y(){return this._y}set y(e){this._y=e,this._onChangeCallback()}get z(){return this._z}set z(e){this._z=e,this._onChangeCallback()}get order(){return this._order}set order(e){this._order=e,this._onChangeCallback()}set(e,t,n,r=this._order){return this._x=e,this._y=t,this._z=n,this._order=r,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._order)}copy(e){return this._x=e._x,this._y=e._y,this._z=e._z,this._order=e._order,this._onChangeCallback(),this}setFromRotationMatrix(e,t=this._order,n=!0){let r=e.elements,o=r[0],c=r[4],l=r[8],u=r[1],h=r[5],p=r[9],d=r[2],m=r[6],g=r[10];switch(t){case"XYZ":this._y=Math.asin(xt(l,-1,1)),Math.abs(l)<.9999999?(this._x=Math.atan2(-p,g),this._z=Math.atan2(-c,o)):(this._x=Math.atan2(m,h),this._z=0);break;case"YXZ":this._x=Math.asin(-xt(p,-1,1)),Math.abs(p)<.9999999?(this._y=Math.atan2(l,g),this._z=Math.atan2(u,h)):(this._y=Math.atan2(-d,o),this._z=0);break;case"ZXY":this._x=Math.asin(xt(m,-1,1)),Math.abs(m)<.9999999?(this._y=Math.atan2(-d,g),this._z=Math.atan2(-c,h)):(this._y=0,this._z=Math.atan2(u,o));break;case"ZYX":this._y=Math.asin(-xt(d,-1,1)),Math.abs(d)<.9999999?(this._x=Math.atan2(m,g),this._z=Math.atan2(u,o)):(this._x=0,this._z=Math.atan2(-c,h));break;case"YZX":this._z=Math.asin(xt(u,-1,1)),Math.abs(u)<.9999999?(this._x=Math.atan2(-p,h),this._y=Math.atan2(-d,o)):(this._x=0,this._y=Math.atan2(l,g));break;case"XZY":this._z=Math.asin(-xt(c,-1,1)),Math.abs(c)<.9999999?(this._x=Math.atan2(m,h),this._y=Math.atan2(l,o)):(this._x=Math.atan2(-p,g),this._y=0);break;default:console.warn("THREE.Euler: .setFromRotationMatrix() encountered an unknown order: "+t)}return this._order=t,n===!0&&this._onChangeCallback(),this}setFromQuaternion(e,t,n){return Od.makeRotationFromQuaternion(e),this.setFromRotationMatrix(Od,t,n)}setFromVector3(e,t=this._order){return this.set(e.x,e.y,e.z,t)}reorder(e){return kd.setFromEuler(this),this.setFromQuaternion(kd,e)}equals(e){return e._x===this._x&&e._y===this._y&&e._z===this._z&&e._order===this._order}fromArray(e){return this._x=e[0],this._y=e[1],this._z=e[2],e[3]!==void 0&&(this._order=e[3]),this._onChangeCallback(),this}toArray(e=[],t=0){return e[t]=this._x,e[t+1]=this._y,e[t+2]=this._z,e[t+3]=this._order,e}_onChange(e){return this._onChangeCallback=e,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._order}};Sn.DEFAULT_ORDER="XYZ";var To=class{constructor(){this.mask=1}set(e){this.mask=(1<<e|0)>>>0}enable(e){this.mask|=1<<e|0}enableAll(){this.mask=-1}toggle(e){this.mask^=1<<e|0}disable(e){this.mask&=~(1<<e|0)}disableAll(){this.mask=0}test(e){return(this.mask&e.mask)!==0}isEnabled(e){return(this.mask&(1<<e|0))!==0}},jy=0,Bd=new j,Ss=new Jn,$i=new Dt,Wa=new j,mo=new j,Ky=new j,Qy=new Jn,zd=new j(1,0,0),Vd=new j(0,1,0),Hd=new j(0,0,1),Gd={type:"added"},ex={type:"removed"},bs={type:"childadded",child:null},Uh={type:"childremoved",child:null},an=class i extends ji{constructor(){super(),this.isObject3D=!0,Object.defineProperty(this,"id",{value:jy++}),this.uuid=Ko(),this.name="",this.type="Object3D",this.parent=null,this.children=[],this.up=i.DEFAULT_UP.clone();let e=new j,t=new Sn,n=new Jn,r=new j(1,1,1);function o(){n.setFromEuler(t,!1)}function c(){t.setFromQuaternion(n,void 0,!1)}t._onChange(o),n._onChange(c),Object.defineProperties(this,{position:{configurable:!0,enumerable:!0,value:e},rotation:{configurable:!0,enumerable:!0,value:t},quaternion:{configurable:!0,enumerable:!0,value:n},scale:{configurable:!0,enumerable:!0,value:r},modelViewMatrix:{value:new Dt},normalMatrix:{value:new ut}}),this.matrix=new Dt,this.matrixWorld=new Dt,this.matrixAutoUpdate=i.DEFAULT_MATRIX_AUTO_UPDATE,this.matrixWorldAutoUpdate=i.DEFAULT_MATRIX_WORLD_AUTO_UPDATE,this.matrixWorldNeedsUpdate=!1,this.layers=new To,this.visible=!0,this.castShadow=!1,this.receiveShadow=!1,this.frustumCulled=!0,this.renderOrder=0,this.animations=[],this.customDepthMaterial=void 0,this.customDistanceMaterial=void 0,this.userData={}}onBeforeShadow(){}onAfterShadow(){}onBeforeRender(){}onAfterRender(){}applyMatrix4(e){this.matrixAutoUpdate&&this.updateMatrix(),this.matrix.premultiply(e),this.matrix.decompose(this.position,this.quaternion,this.scale)}applyQuaternion(e){return this.quaternion.premultiply(e),this}setRotationFromAxisAngle(e,t){this.quaternion.setFromAxisAngle(e,t)}setRotationFromEuler(e){this.quaternion.setFromEuler(e,!0)}setRotationFromMatrix(e){this.quaternion.setFromRotationMatrix(e)}setRotationFromQuaternion(e){this.quaternion.copy(e)}rotateOnAxis(e,t){return Ss.setFromAxisAngle(e,t),this.quaternion.multiply(Ss),this}rotateOnWorldAxis(e,t){return Ss.setFromAxisAngle(e,t),this.quaternion.premultiply(Ss),this}rotateX(e){return this.rotateOnAxis(zd,e)}rotateY(e){return this.rotateOnAxis(Vd,e)}rotateZ(e){return this.rotateOnAxis(Hd,e)}translateOnAxis(e,t){return Bd.copy(e).applyQuaternion(this.quaternion),this.position.add(Bd.multiplyScalar(t)),this}translateX(e){return this.translateOnAxis(zd,e)}translateY(e){return this.translateOnAxis(Vd,e)}translateZ(e){return this.translateOnAxis(Hd,e)}localToWorld(e){return this.updateWorldMatrix(!0,!1),e.applyMatrix4(this.matrixWorld)}worldToLocal(e){return this.updateWorldMatrix(!0,!1),e.applyMatrix4($i.copy(this.matrixWorld).invert())}lookAt(e,t,n){e.isVector3?Wa.copy(e):Wa.set(e,t,n);let r=this.parent;this.updateWorldMatrix(!0,!1),mo.setFromMatrixPosition(this.matrixWorld),this.isCamera||this.isLight?$i.lookAt(mo,Wa,this.up):$i.lookAt(Wa,mo,this.up),this.quaternion.setFromRotationMatrix($i),r&&($i.extractRotation(r.matrixWorld),Ss.setFromRotationMatrix($i),this.quaternion.premultiply(Ss.invert()))}add(e){if(arguments.length>1){for(let t=0;t<arguments.length;t++)this.add(arguments[t]);return this}return e===this?(console.error("THREE.Object3D.add: object can't be added as a child of itself.",e),this):(e&&e.isObject3D?(e.removeFromParent(),e.parent=this,this.children.push(e),e.dispatchEvent(Gd),bs.child=e,this.dispatchEvent(bs),bs.child=null):console.error("THREE.Object3D.add: object not an instance of THREE.Object3D.",e),this)}remove(e){if(arguments.length>1){for(let n=0;n<arguments.length;n++)this.remove(arguments[n]);return this}let t=this.children.indexOf(e);return t!==-1&&(e.parent=null,this.children.splice(t,1),e.dispatchEvent(ex),Uh.child=e,this.dispatchEvent(Uh),Uh.child=null),this}removeFromParent(){let e=this.parent;return e!==null&&e.remove(this),this}clear(){return this.remove(...this.children)}attach(e){return this.updateWorldMatrix(!0,!1),$i.copy(this.matrixWorld).invert(),e.parent!==null&&(e.parent.updateWorldMatrix(!0,!1),$i.multiply(e.parent.matrixWorld)),e.applyMatrix4($i),e.removeFromParent(),e.parent=this,this.children.push(e),e.updateWorldMatrix(!1,!0),e.dispatchEvent(Gd),bs.child=e,this.dispatchEvent(bs),bs.child=null,this}getObjectById(e){return this.getObjectByProperty("id",e)}getObjectByName(e){return this.getObjectByProperty("name",e)}getObjectByProperty(e,t){if(this[e]===t)return this;for(let n=0,r=this.children.length;n<r;n++){let c=this.children[n].getObjectByProperty(e,t);if(c!==void 0)return c}}getObjectsByProperty(e,t,n=[]){this[e]===t&&n.push(this);let r=this.children;for(let o=0,c=r.length;o<c;o++)r[o].getObjectsByProperty(e,t,n);return n}getWorldPosition(e){return this.updateWorldMatrix(!0,!1),e.setFromMatrixPosition(this.matrixWorld)}getWorldQuaternion(e){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(mo,e,Ky),e}getWorldScale(e){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(mo,Qy,e),e}getWorldDirection(e){this.updateWorldMatrix(!0,!1);let t=this.matrixWorld.elements;return e.set(t[8],t[9],t[10]).normalize()}raycast(){}traverse(e){e(this);let t=this.children;for(let n=0,r=t.length;n<r;n++)t[n].traverse(e)}traverseVisible(e){if(this.visible===!1)return;e(this);let t=this.children;for(let n=0,r=t.length;n<r;n++)t[n].traverseVisible(e)}traverseAncestors(e){let t=this.parent;t!==null&&(e(t),t.traverseAncestors(e))}updateMatrix(){this.matrix.compose(this.position,this.quaternion,this.scale),this.matrixWorldNeedsUpdate=!0}updateMatrixWorld(e){this.matrixAutoUpdate&&this.updateMatrix(),(this.matrixWorldNeedsUpdate||e)&&(this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),this.matrixWorldNeedsUpdate=!1,e=!0);let t=this.children;for(let n=0,r=t.length;n<r;n++)t[n].updateMatrixWorld(e)}updateWorldMatrix(e,t){let n=this.parent;if(e===!0&&n!==null&&n.updateWorldMatrix(!0,!1),this.matrixAutoUpdate&&this.updateMatrix(),this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),t===!0){let r=this.children;for(let o=0,c=r.length;o<c;o++)r[o].updateWorldMatrix(!1,!0)}}toJSON(e){let t=e===void 0||typeof e=="string",n={};t&&(e={geometries:{},materials:{},textures:{},images:{},shapes:{},skeletons:{},animations:{},nodes:{}},n.metadata={version:4.7,type:"Object",generator:"Object3D.toJSON"});let r={};r.uuid=this.uuid,r.type=this.type,this.name!==""&&(r.name=this.name),this.castShadow===!0&&(r.castShadow=!0),this.receiveShadow===!0&&(r.receiveShadow=!0),this.visible===!1&&(r.visible=!1),this.frustumCulled===!1&&(r.frustumCulled=!1),this.renderOrder!==0&&(r.renderOrder=this.renderOrder),Object.keys(this.userData).length>0&&(r.userData=this.userData),r.layers=this.layers.mask,r.matrix=this.matrix.toArray(),r.up=this.up.toArray(),this.matrixAutoUpdate===!1&&(r.matrixAutoUpdate=!1),this.isInstancedMesh&&(r.type="InstancedMesh",r.count=this.count,r.instanceMatrix=this.instanceMatrix.toJSON(),this.instanceColor!==null&&(r.instanceColor=this.instanceColor.toJSON())),this.isBatchedMesh&&(r.type="BatchedMesh",r.perObjectFrustumCulled=this.perObjectFrustumCulled,r.sortObjects=this.sortObjects,r.drawRanges=this._drawRanges,r.reservedRanges=this._reservedRanges,r.geometryInfo=this._geometryInfo.map(l=>({...l,boundingBox:l.boundingBox?l.boundingBox.toJSON():void 0,boundingSphere:l.boundingSphere?l.boundingSphere.toJSON():void 0})),r.instanceInfo=this._instanceInfo.map(l=>({...l})),r.availableInstanceIds=this._availableInstanceIds.slice(),r.availableGeometryIds=this._availableGeometryIds.slice(),r.nextIndexStart=this._nextIndexStart,r.nextVertexStart=this._nextVertexStart,r.geometryCount=this._geometryCount,r.maxInstanceCount=this._maxInstanceCount,r.maxVertexCount=this._maxVertexCount,r.maxIndexCount=this._maxIndexCount,r.geometryInitialized=this._geometryInitialized,r.matricesTexture=this._matricesTexture.toJSON(e),r.indirectTexture=this._indirectTexture.toJSON(e),this._colorsTexture!==null&&(r.colorsTexture=this._colorsTexture.toJSON(e)),this.boundingSphere!==null&&(r.boundingSphere=this.boundingSphere.toJSON()),this.boundingBox!==null&&(r.boundingBox=this.boundingBox.toJSON()));function o(l,u){return l[u.uuid]===void 0&&(l[u.uuid]=u.toJSON(e)),u.uuid}if(this.isScene)this.background&&(this.background.isColor?r.background=this.background.toJSON():this.background.isTexture&&(r.background=this.background.toJSON(e).uuid)),this.environment&&this.environment.isTexture&&this.environment.isRenderTargetTexture!==!0&&(r.environment=this.environment.toJSON(e).uuid);else if(this.isMesh||this.isLine||this.isPoints){r.geometry=o(e.geometries,this.geometry);let l=this.geometry.parameters;if(l!==void 0&&l.shapes!==void 0){let u=l.shapes;if(Array.isArray(u))for(let h=0,p=u.length;h<p;h++){let d=u[h];o(e.shapes,d)}else o(e.shapes,u)}}if(this.isSkinnedMesh&&(r.bindMode=this.bindMode,r.bindMatrix=this.bindMatrix.toArray(),this.skeleton!==void 0&&(o(e.skeletons,this.skeleton),r.skeleton=this.skeleton.uuid)),this.material!==void 0)if(Array.isArray(this.material)){let l=[];for(let u=0,h=this.material.length;u<h;u++)l.push(o(e.materials,this.material[u]));r.material=l}else r.material=o(e.materials,this.material);if(this.children.length>0){r.children=[];for(let l=0;l<this.children.length;l++)r.children.push(this.children[l].toJSON(e).object)}if(this.animations.length>0){r.animations=[];for(let l=0;l<this.animations.length;l++){let u=this.animations[l];r.animations.push(o(e.animations,u))}}if(t){let l=c(e.geometries),u=c(e.materials),h=c(e.textures),p=c(e.images),d=c(e.shapes),m=c(e.skeletons),g=c(e.animations),x=c(e.nodes);l.length>0&&(n.geometries=l),u.length>0&&(n.materials=u),h.length>0&&(n.textures=h),p.length>0&&(n.images=p),d.length>0&&(n.shapes=d),m.length>0&&(n.skeletons=m),g.length>0&&(n.animations=g),x.length>0&&(n.nodes=x)}return n.object=r,n;function c(l){let u=[];for(let h in l){let p=l[h];delete p.metadata,u.push(p)}return u}}clone(e){return new this.constructor().copy(this,e)}copy(e,t=!0){if(this.name=e.name,this.up.copy(e.up),this.position.copy(e.position),this.rotation.order=e.rotation.order,this.quaternion.copy(e.quaternion),this.scale.copy(e.scale),this.matrix.copy(e.matrix),this.matrixWorld.copy(e.matrixWorld),this.matrixAutoUpdate=e.matrixAutoUpdate,this.matrixWorldAutoUpdate=e.matrixWorldAutoUpdate,this.matrixWorldNeedsUpdate=e.matrixWorldNeedsUpdate,this.layers.mask=e.layers.mask,this.visible=e.visible,this.castShadow=e.castShadow,this.receiveShadow=e.receiveShadow,this.frustumCulled=e.frustumCulled,this.renderOrder=e.renderOrder,this.animations=e.animations.slice(),this.userData=JSON.parse(JSON.stringify(e.userData)),t===!0)for(let n=0;n<e.children.length;n++){let r=e.children[n];this.add(r.clone())}return this}};an.DEFAULT_UP=new j(0,1,0);an.DEFAULT_MATRIX_AUTO_UPDATE=!0;an.DEFAULT_MATRIX_WORLD_AUTO_UPDATE=!0;var si=new j,Yi=new j,Nh=new j,Zi=new j,Ms=new j,ws=new j,Wd=new j,Oh=new j,kh=new j,Bh=new j,zh=new Rt,Vh=new Rt,Hh=new Rt,pr=class i{constructor(e=new j,t=new j,n=new j){this.a=e,this.b=t,this.c=n}static getNormal(e,t,n,r){r.subVectors(n,t),si.subVectors(e,t),r.cross(si);let o=r.lengthSq();return o>0?r.multiplyScalar(1/Math.sqrt(o)):r.set(0,0,0)}static getBarycoord(e,t,n,r,o){si.subVectors(r,t),Yi.subVectors(n,t),Nh.subVectors(e,t);let c=si.dot(si),l=si.dot(Yi),u=si.dot(Nh),h=Yi.dot(Yi),p=Yi.dot(Nh),d=c*h-l*l;if(d===0)return o.set(0,0,0),null;let m=1/d,g=(h*u-l*p)*m,x=(c*p-l*u)*m;return o.set(1-g-x,x,g)}static containsPoint(e,t,n,r){return this.getBarycoord(e,t,n,r,Zi)===null?!1:Zi.x>=0&&Zi.y>=0&&Zi.x+Zi.y<=1}static getInterpolation(e,t,n,r,o,c,l,u){return this.getBarycoord(e,t,n,r,Zi)===null?(u.x=0,u.y=0,"z"in u&&(u.z=0),"w"in u&&(u.w=0),null):(u.setScalar(0),u.addScaledVector(o,Zi.x),u.addScaledVector(c,Zi.y),u.addScaledVector(l,Zi.z),u)}static getInterpolatedAttribute(e,t,n,r,o,c){return zh.setScalar(0),Vh.setScalar(0),Hh.setScalar(0),zh.fromBufferAttribute(e,t),Vh.fromBufferAttribute(e,n),Hh.fromBufferAttribute(e,r),c.setScalar(0),c.addScaledVector(zh,o.x),c.addScaledVector(Vh,o.y),c.addScaledVector(Hh,o.z),c}static isFrontFacing(e,t,n,r){return si.subVectors(n,t),Yi.subVectors(e,t),si.cross(Yi).dot(r)<0}set(e,t,n){return this.a.copy(e),this.b.copy(t),this.c.copy(n),this}setFromPointsAndIndices(e,t,n,r){return this.a.copy(e[t]),this.b.copy(e[n]),this.c.copy(e[r]),this}setFromAttributeAndIndices(e,t,n,r){return this.a.fromBufferAttribute(e,t),this.b.fromBufferAttribute(e,n),this.c.fromBufferAttribute(e,r),this}clone(){return new this.constructor().copy(this)}copy(e){return this.a.copy(e.a),this.b.copy(e.b),this.c.copy(e.c),this}getArea(){return si.subVectors(this.c,this.b),Yi.subVectors(this.a,this.b),si.cross(Yi).length()*.5}getMidpoint(e){return e.addVectors(this.a,this.b).add(this.c).multiplyScalar(1/3)}getNormal(e){return i.getNormal(this.a,this.b,this.c,e)}getPlane(e){return e.setFromCoplanarPoints(this.a,this.b,this.c)}getBarycoord(e,t){return i.getBarycoord(e,this.a,this.b,this.c,t)}getInterpolation(e,t,n,r,o){return i.getInterpolation(e,this.a,this.b,this.c,t,n,r,o)}containsPoint(e){return i.containsPoint(e,this.a,this.b,this.c)}isFrontFacing(e){return i.isFrontFacing(this.a,this.b,this.c,e)}intersectsBox(e){return e.intersectsTriangle(this)}closestPointToPoint(e,t){let n=this.a,r=this.b,o=this.c,c,l;Ms.subVectors(r,n),ws.subVectors(o,n),Oh.subVectors(e,n);let u=Ms.dot(Oh),h=ws.dot(Oh);if(u<=0&&h<=0)return t.copy(n);kh.subVectors(e,r);let p=Ms.dot(kh),d=ws.dot(kh);if(p>=0&&d<=p)return t.copy(r);let m=u*d-p*h;if(m<=0&&u>=0&&p<=0)return c=u/(u-p),t.copy(n).addScaledVector(Ms,c);Bh.subVectors(e,o);let g=Ms.dot(Bh),x=ws.dot(Bh);if(x>=0&&g<=x)return t.copy(o);let b=g*h-u*x;if(b<=0&&h>=0&&x<=0)return l=h/(h-x),t.copy(n).addScaledVector(ws,l);let y=p*x-g*d;if(y<=0&&d-p>=0&&g-x>=0)return Wd.subVectors(o,r),l=(d-p)/(d-p+(g-x)),t.copy(r).addScaledVector(Wd,l);let v=1/(y+b+m);return c=b*v,l=m*v,t.copy(n).addScaledVector(Ms,c).addScaledVector(ws,l)}equals(e){return e.a.equals(this.a)&&e.b.equals(this.b)&&e.c.equals(this.c)}},qp={aliceblue:15792383,antiquewhite:16444375,aqua:65535,aquamarine:8388564,azure:15794175,beige:16119260,bisque:16770244,black:0,blanchedalmond:16772045,blue:255,blueviolet:9055202,brown:10824234,burlywood:14596231,cadetblue:6266528,chartreuse:8388352,chocolate:13789470,coral:16744272,cornflowerblue:6591981,cornsilk:16775388,crimson:14423100,cyan:65535,darkblue:139,darkcyan:35723,darkgoldenrod:12092939,darkgray:11119017,darkgreen:25600,darkgrey:11119017,darkkhaki:12433259,darkmagenta:9109643,darkolivegreen:5597999,darkorange:16747520,darkorchid:10040012,darkred:9109504,darksalmon:15308410,darkseagreen:9419919,darkslateblue:4734347,darkslategray:3100495,darkslategrey:3100495,darkturquoise:52945,darkviolet:9699539,deeppink:16716947,deepskyblue:49151,dimgray:6908265,dimgrey:6908265,dodgerblue:2003199,firebrick:11674146,floralwhite:16775920,forestgreen:2263842,fuchsia:16711935,gainsboro:14474460,ghostwhite:16316671,gold:16766720,goldenrod:14329120,gray:8421504,green:32768,greenyellow:11403055,grey:8421504,honeydew:15794160,hotpink:16738740,indianred:13458524,indigo:4915330,ivory:16777200,khaki:15787660,lavender:15132410,lavenderblush:16773365,lawngreen:8190976,lemonchiffon:16775885,lightblue:11393254,lightcoral:15761536,lightcyan:14745599,lightgoldenrodyellow:16448210,lightgray:13882323,lightgreen:9498256,lightgrey:13882323,lightpink:16758465,lightsalmon:16752762,lightseagreen:2142890,lightskyblue:8900346,lightslategray:7833753,lightslategrey:7833753,lightsteelblue:11584734,lightyellow:16777184,lime:65280,limegreen:3329330,linen:16445670,magenta:16711935,maroon:8388608,mediumaquamarine:6737322,mediumblue:205,mediumorchid:12211667,mediumpurple:9662683,mediumseagreen:3978097,mediumslateblue:8087790,mediumspringgreen:64154,mediumturquoise:4772300,mediumvioletred:13047173,midnightblue:1644912,mintcream:16121850,mistyrose:16770273,moccasin:16770229,navajowhite:16768685,navy:128,oldlace:16643558,olive:8421376,olivedrab:7048739,orange:16753920,orangered:16729344,orchid:14315734,palegoldenrod:15657130,palegreen:10025880,paleturquoise:11529966,palevioletred:14381203,papayawhip:16773077,peachpuff:16767673,peru:13468991,pink:16761035,plum:14524637,powderblue:11591910,purple:8388736,rebeccapurple:6697881,red:16711680,rosybrown:12357519,royalblue:4286945,saddlebrown:9127187,salmon:16416882,sandybrown:16032864,seagreen:3050327,seashell:16774638,sienna:10506797,silver:12632256,skyblue:8900331,slateblue:6970061,slategray:7372944,slategrey:7372944,snow:16775930,springgreen:65407,steelblue:4620980,tan:13808780,teal:32896,thistle:14204888,tomato:16737095,turquoise:4251856,violet:15631086,wheat:16113331,white:16777215,whitesmoke:16119285,yellow:16776960,yellowgreen:10145074},fr={h:0,s:0,l:0},Xa={h:0,s:0,l:0};function Gh(i,e,t){return t<0&&(t+=1),t>1&&(t-=1),t<1/6?i+(e-i)*6*t:t<1/2?e:t<2/3?i+(e-i)*6*(2/3-t):i}var Je=class{constructor(e,t,n){return this.isColor=!0,this.r=1,this.g=1,this.b=1,this.set(e,t,n)}set(e,t,n){if(t===void 0&&n===void 0){let r=e;r&&r.isColor?this.copy(r):typeof r=="number"?this.setHex(r):typeof r=="string"&&this.setStyle(r)}else this.setRGB(e,t,n);return this}setScalar(e){return this.r=e,this.g=e,this.b=e,this}setHex(e,t=vn){return e=Math.floor(e),this.r=(e>>16&255)/255,this.g=(e>>8&255)/255,this.b=(e&255)/255,bt.colorSpaceToWorking(this,t),this}setRGB(e,t,n,r=bt.workingColorSpace){return this.r=e,this.g=t,this.b=n,bt.colorSpaceToWorking(this,r),this}setHSL(e,t,n,r=bt.workingColorSpace){if(e=Wy(e,1),t=xt(t,0,1),n=xt(n,0,1),t===0)this.r=this.g=this.b=n;else{let o=n<=.5?n*(1+t):n+t-n*t,c=2*n-o;this.r=Gh(c,o,e+1/3),this.g=Gh(c,o,e),this.b=Gh(c,o,e-1/3)}return bt.colorSpaceToWorking(this,r),this}setStyle(e,t=vn){function n(o){o!==void 0&&parseFloat(o)<1&&console.warn("THREE.Color: Alpha component of "+e+" will be ignored.")}let r;if(r=/^(\w+)\(([^\)]*)\)/.exec(e)){let o,c=r[1],l=r[2];switch(c){case"rgb":case"rgba":if(o=/^\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(o[4]),this.setRGB(Math.min(255,parseInt(o[1],10))/255,Math.min(255,parseInt(o[2],10))/255,Math.min(255,parseInt(o[3],10))/255,t);if(o=/^\s*(\d+)\%\s*,\s*(\d+)\%\s*,\s*(\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(o[4]),this.setRGB(Math.min(100,parseInt(o[1],10))/100,Math.min(100,parseInt(o[2],10))/100,Math.min(100,parseInt(o[3],10))/100,t);break;case"hsl":case"hsla":if(o=/^\s*(\d*\.?\d+)\s*,\s*(\d*\.?\d+)\%\s*,\s*(\d*\.?\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(l))return n(o[4]),this.setHSL(parseFloat(o[1])/360,parseFloat(o[2])/100,parseFloat(o[3])/100,t);break;default:console.warn("THREE.Color: Unknown color model "+e)}}else if(r=/^\#([A-Fa-f\d]+)$/.exec(e)){let o=r[1],c=o.length;if(c===3)return this.setRGB(parseInt(o.charAt(0),16)/15,parseInt(o.charAt(1),16)/15,parseInt(o.charAt(2),16)/15,t);if(c===6)return this.setHex(parseInt(o,16),t);console.warn("THREE.Color: Invalid hex color "+e)}else if(e&&e.length>0)return this.setColorName(e,t);return this}setColorName(e,t=vn){let n=qp[e.toLowerCase()];return n!==void 0?this.setHex(n,t):console.warn("THREE.Color: Unknown color "+e),this}clone(){return new this.constructor(this.r,this.g,this.b)}copy(e){return this.r=e.r,this.g=e.g,this.b=e.b,this}copySRGBToLinear(e){return this.r=Ji(e.r),this.g=Ji(e.g),this.b=Ji(e.b),this}copyLinearToSRGB(e){return this.r=Rs(e.r),this.g=Rs(e.g),this.b=Rs(e.b),this}convertSRGBToLinear(){return this.copySRGBToLinear(this),this}convertLinearToSRGB(){return this.copyLinearToSRGB(this),this}getHex(e=vn){return bt.workingToColorSpace(pn.copy(this),e),Math.round(xt(pn.r*255,0,255))*65536+Math.round(xt(pn.g*255,0,255))*256+Math.round(xt(pn.b*255,0,255))}getHexString(e=vn){return("000000"+this.getHex(e).toString(16)).slice(-6)}getHSL(e,t=bt.workingColorSpace){bt.workingToColorSpace(pn.copy(this),t);let n=pn.r,r=pn.g,o=pn.b,c=Math.max(n,r,o),l=Math.min(n,r,o),u,h,p=(l+c)/2;if(l===c)u=0,h=0;else{let d=c-l;switch(h=p<=.5?d/(c+l):d/(2-c-l),c){case n:u=(r-o)/d+(r<o?6:0);break;case r:u=(o-n)/d+2;break;case o:u=(n-r)/d+4;break}u/=6}return e.h=u,e.s=h,e.l=p,e}getRGB(e,t=bt.workingColorSpace){return bt.workingToColorSpace(pn.copy(this),t),e.r=pn.r,e.g=pn.g,e.b=pn.b,e}getStyle(e=vn){bt.workingToColorSpace(pn.copy(this),e);let t=pn.r,n=pn.g,r=pn.b;return e!==vn?`color(${e} ${t.toFixed(3)} ${n.toFixed(3)} ${r.toFixed(3)})`:`rgb(${Math.round(t*255)},${Math.round(n*255)},${Math.round(r*255)})`}offsetHSL(e,t,n){return this.getHSL(fr),this.setHSL(fr.h+e,fr.s+t,fr.l+n)}add(e){return this.r+=e.r,this.g+=e.g,this.b+=e.b,this}addColors(e,t){return this.r=e.r+t.r,this.g=e.g+t.g,this.b=e.b+t.b,this}addScalar(e){return this.r+=e,this.g+=e,this.b+=e,this}sub(e){return this.r=Math.max(0,this.r-e.r),this.g=Math.max(0,this.g-e.g),this.b=Math.max(0,this.b-e.b),this}multiply(e){return this.r*=e.r,this.g*=e.g,this.b*=e.b,this}multiplyScalar(e){return this.r*=e,this.g*=e,this.b*=e,this}lerp(e,t){return this.r+=(e.r-this.r)*t,this.g+=(e.g-this.g)*t,this.b+=(e.b-this.b)*t,this}lerpColors(e,t,n){return this.r=e.r+(t.r-e.r)*n,this.g=e.g+(t.g-e.g)*n,this.b=e.b+(t.b-e.b)*n,this}lerpHSL(e,t){this.getHSL(fr),e.getHSL(Xa);let n=Eh(fr.h,Xa.h,t),r=Eh(fr.s,Xa.s,t),o=Eh(fr.l,Xa.l,t);return this.setHSL(n,r,o),this}setFromVector3(e){return this.r=e.x,this.g=e.y,this.b=e.z,this}applyMatrix3(e){let t=this.r,n=this.g,r=this.b,o=e.elements;return this.r=o[0]*t+o[3]*n+o[6]*r,this.g=o[1]*t+o[4]*n+o[7]*r,this.b=o[2]*t+o[5]*n+o[8]*r,this}equals(e){return e.r===this.r&&e.g===this.g&&e.b===this.b}fromArray(e,t=0){return this.r=e[t],this.g=e[t+1],this.b=e[t+2],this}toArray(e=[],t=0){return e[t]=this.r,e[t+1]=this.g,e[t+2]=this.b,e}fromBufferAttribute(e,t){return this.r=e.getX(t),this.g=e.getY(t),this.b=e.getZ(t),this}toJSON(){return this.getHex()}*[Symbol.iterator](){yield this.r,yield this.g,yield this.b}},pn=new Je;Je.NAMES=qp;var tx=0,Di=class extends ji{constructor(){super(),this.isMaterial=!0,Object.defineProperty(this,"id",{value:tx++}),this.uuid=Ko(),this.name="",this.type="Material",this.blending=Vr,this.side=ci,this.vertexColors=!1,this.opacity=1,this.transparent=!1,this.alphaHash=!1,this.blendSrc=oc,this.blendDst=ac,this.blendEquation=gr,this.blendSrcAlpha=null,this.blendDstAlpha=null,this.blendEquationAlpha=null,this.blendColor=new Je(0,0,0),this.blendAlpha=0,this.depthFunc=Hr,this.depthTest=!0,this.depthWrite=!0,this.stencilWriteMask=255,this.stencilFunc=Kh,this.stencilRef=0,this.stencilFuncMask=255,this.stencilFail=zr,this.stencilZFail=zr,this.stencilZPass=zr,this.stencilWrite=!1,this.clippingPlanes=null,this.clipIntersection=!1,this.clipShadows=!1,this.shadowSide=null,this.colorWrite=!0,this.precision=null,this.polygonOffset=!1,this.polygonOffsetFactor=0,this.polygonOffsetUnits=0,this.dithering=!1,this.alphaToCoverage=!1,this.premultipliedAlpha=!1,this.forceSinglePass=!1,this.allowOverride=!0,this.visible=!0,this.toneMapped=!0,this.userData={},this.version=0,this._alphaTest=0}get alphaTest(){return this._alphaTest}set alphaTest(e){this._alphaTest>0!=e>0&&this.version++,this._alphaTest=e}onBeforeRender(){}onBeforeCompile(){}customProgramCacheKey(){return this.onBeforeCompile.toString()}setValues(e){if(e!==void 0)for(let t in e){let n=e[t];if(n===void 0){console.warn(`THREE.Material: parameter '${t}' has value of undefined.`);continue}let r=this[t];if(r===void 0){console.warn(`THREE.Material: '${t}' is not a property of THREE.${this.type}.`);continue}r&&r.isColor?r.set(n):r&&r.isVector3&&n&&n.isVector3?r.copy(n):this[t]=n}}toJSON(e){let t=e===void 0||typeof e=="string";t&&(e={textures:{},images:{}});let n={metadata:{version:4.7,type:"Material",generator:"Material.toJSON"}};n.uuid=this.uuid,n.type=this.type,this.name!==""&&(n.name=this.name),this.color&&this.color.isColor&&(n.color=this.color.getHex()),this.roughness!==void 0&&(n.roughness=this.roughness),this.metalness!==void 0&&(n.metalness=this.metalness),this.sheen!==void 0&&(n.sheen=this.sheen),this.sheenColor&&this.sheenColor.isColor&&(n.sheenColor=this.sheenColor.getHex()),this.sheenRoughness!==void 0&&(n.sheenRoughness=this.sheenRoughness),this.emissive&&this.emissive.isColor&&(n.emissive=this.emissive.getHex()),this.emissiveIntensity!==void 0&&this.emissiveIntensity!==1&&(n.emissiveIntensity=this.emissiveIntensity),this.specular&&this.specular.isColor&&(n.specular=this.specular.getHex()),this.specularIntensity!==void 0&&(n.specularIntensity=this.specularIntensity),this.specularColor&&this.specularColor.isColor&&(n.specularColor=this.specularColor.getHex()),this.shininess!==void 0&&(n.shininess=this.shininess),this.clearcoat!==void 0&&(n.clearcoat=this.clearcoat),this.clearcoatRoughness!==void 0&&(n.clearcoatRoughness=this.clearcoatRoughness),this.clearcoatMap&&this.clearcoatMap.isTexture&&(n.clearcoatMap=this.clearcoatMap.toJSON(e).uuid),this.clearcoatRoughnessMap&&this.clearcoatRoughnessMap.isTexture&&(n.clearcoatRoughnessMap=this.clearcoatRoughnessMap.toJSON(e).uuid),this.clearcoatNormalMap&&this.clearcoatNormalMap.isTexture&&(n.clearcoatNormalMap=this.clearcoatNormalMap.toJSON(e).uuid,n.clearcoatNormalScale=this.clearcoatNormalScale.toArray()),this.sheenColorMap&&this.sheenColorMap.isTexture&&(n.sheenColorMap=this.sheenColorMap.toJSON(e).uuid),this.sheenRoughnessMap&&this.sheenRoughnessMap.isTexture&&(n.sheenRoughnessMap=this.sheenRoughnessMap.toJSON(e).uuid),this.dispersion!==void 0&&(n.dispersion=this.dispersion),this.iridescence!==void 0&&(n.iridescence=this.iridescence),this.iridescenceIOR!==void 0&&(n.iridescenceIOR=this.iridescenceIOR),this.iridescenceThicknessRange!==void 0&&(n.iridescenceThicknessRange=this.iridescenceThicknessRange),this.iridescenceMap&&this.iridescenceMap.isTexture&&(n.iridescenceMap=this.iridescenceMap.toJSON(e).uuid),this.iridescenceThicknessMap&&this.iridescenceThicknessMap.isTexture&&(n.iridescenceThicknessMap=this.iridescenceThicknessMap.toJSON(e).uuid),this.anisotropy!==void 0&&(n.anisotropy=this.anisotropy),this.anisotropyRotation!==void 0&&(n.anisotropyRotation=this.anisotropyRotation),this.anisotropyMap&&this.anisotropyMap.isTexture&&(n.anisotropyMap=this.anisotropyMap.toJSON(e).uuid),this.map&&this.map.isTexture&&(n.map=this.map.toJSON(e).uuid),this.matcap&&this.matcap.isTexture&&(n.matcap=this.matcap.toJSON(e).uuid),this.alphaMap&&this.alphaMap.isTexture&&(n.alphaMap=this.alphaMap.toJSON(e).uuid),this.lightMap&&this.lightMap.isTexture&&(n.lightMap=this.lightMap.toJSON(e).uuid,n.lightMapIntensity=this.lightMapIntensity),this.aoMap&&this.aoMap.isTexture&&(n.aoMap=this.aoMap.toJSON(e).uuid,n.aoMapIntensity=this.aoMapIntensity),this.bumpMap&&this.bumpMap.isTexture&&(n.bumpMap=this.bumpMap.toJSON(e).uuid,n.bumpScale=this.bumpScale),this.normalMap&&this.normalMap.isTexture&&(n.normalMap=this.normalMap.toJSON(e).uuid,n.normalMapType=this.normalMapType,n.normalScale=this.normalScale.toArray()),this.displacementMap&&this.displacementMap.isTexture&&(n.displacementMap=this.displacementMap.toJSON(e).uuid,n.displacementScale=this.displacementScale,n.displacementBias=this.displacementBias),this.roughnessMap&&this.roughnessMap.isTexture&&(n.roughnessMap=this.roughnessMap.toJSON(e).uuid),this.metalnessMap&&this.metalnessMap.isTexture&&(n.metalnessMap=this.metalnessMap.toJSON(e).uuid),this.emissiveMap&&this.emissiveMap.isTexture&&(n.emissiveMap=this.emissiveMap.toJSON(e).uuid),this.specularMap&&this.specularMap.isTexture&&(n.specularMap=this.specularMap.toJSON(e).uuid),this.specularIntensityMap&&this.specularIntensityMap.isTexture&&(n.specularIntensityMap=this.specularIntensityMap.toJSON(e).uuid),this.specularColorMap&&this.specularColorMap.isTexture&&(n.specularColorMap=this.specularColorMap.toJSON(e).uuid),this.envMap&&this.envMap.isTexture&&(n.envMap=this.envMap.toJSON(e).uuid,this.combine!==void 0&&(n.combine=this.combine)),this.envMapRotation!==void 0&&(n.envMapRotation=this.envMapRotation.toArray()),this.envMapIntensity!==void 0&&(n.envMapIntensity=this.envMapIntensity),this.reflectivity!==void 0&&(n.reflectivity=this.reflectivity),this.refractionRatio!==void 0&&(n.refractionRatio=this.refractionRatio),this.gradientMap&&this.gradientMap.isTexture&&(n.gradientMap=this.gradientMap.toJSON(e).uuid),this.transmission!==void 0&&(n.transmission=this.transmission),this.transmissionMap&&this.transmissionMap.isTexture&&(n.transmissionMap=this.transmissionMap.toJSON(e).uuid),this.thickness!==void 0&&(n.thickness=this.thickness),this.thicknessMap&&this.thicknessMap.isTexture&&(n.thicknessMap=this.thicknessMap.toJSON(e).uuid),this.attenuationDistance!==void 0&&this.attenuationDistance!==1/0&&(n.attenuationDistance=this.attenuationDistance),this.attenuationColor!==void 0&&(n.attenuationColor=this.attenuationColor.getHex()),this.size!==void 0&&(n.size=this.size),this.shadowSide!==null&&(n.shadowSide=this.shadowSide),this.sizeAttenuation!==void 0&&(n.sizeAttenuation=this.sizeAttenuation),this.blending!==Vr&&(n.blending=this.blending),this.side!==ci&&(n.side=this.side),this.vertexColors===!0&&(n.vertexColors=!0),this.opacity<1&&(n.opacity=this.opacity),this.transparent===!0&&(n.transparent=!0),this.blendSrc!==oc&&(n.blendSrc=this.blendSrc),this.blendDst!==ac&&(n.blendDst=this.blendDst),this.blendEquation!==gr&&(n.blendEquation=this.blendEquation),this.blendSrcAlpha!==null&&(n.blendSrcAlpha=this.blendSrcAlpha),this.blendDstAlpha!==null&&(n.blendDstAlpha=this.blendDstAlpha),this.blendEquationAlpha!==null&&(n.blendEquationAlpha=this.blendEquationAlpha),this.blendColor&&this.blendColor.isColor&&(n.blendColor=this.blendColor.getHex()),this.blendAlpha!==0&&(n.blendAlpha=this.blendAlpha),this.depthFunc!==Hr&&(n.depthFunc=this.depthFunc),this.depthTest===!1&&(n.depthTest=this.depthTest),this.depthWrite===!1&&(n.depthWrite=this.depthWrite),this.colorWrite===!1&&(n.colorWrite=this.colorWrite),this.stencilWriteMask!==255&&(n.stencilWriteMask=this.stencilWriteMask),this.stencilFunc!==Kh&&(n.stencilFunc=this.stencilFunc),this.stencilRef!==0&&(n.stencilRef=this.stencilRef),this.stencilFuncMask!==255&&(n.stencilFuncMask=this.stencilFuncMask),this.stencilFail!==zr&&(n.stencilFail=this.stencilFail),this.stencilZFail!==zr&&(n.stencilZFail=this.stencilZFail),this.stencilZPass!==zr&&(n.stencilZPass=this.stencilZPass),this.stencilWrite===!0&&(n.stencilWrite=this.stencilWrite),this.rotation!==void 0&&this.rotation!==0&&(n.rotation=this.rotation),this.polygonOffset===!0&&(n.polygonOffset=!0),this.polygonOffsetFactor!==0&&(n.polygonOffsetFactor=this.polygonOffsetFactor),this.polygonOffsetUnits!==0&&(n.polygonOffsetUnits=this.polygonOffsetUnits),this.linewidth!==void 0&&this.linewidth!==1&&(n.linewidth=this.linewidth),this.dashSize!==void 0&&(n.dashSize=this.dashSize),this.gapSize!==void 0&&(n.gapSize=this.gapSize),this.scale!==void 0&&(n.scale=this.scale),this.dithering===!0&&(n.dithering=!0),this.alphaTest>0&&(n.alphaTest=this.alphaTest),this.alphaHash===!0&&(n.alphaHash=!0),this.alphaToCoverage===!0&&(n.alphaToCoverage=!0),this.premultipliedAlpha===!0&&(n.premultipliedAlpha=!0),this.forceSinglePass===!0&&(n.forceSinglePass=!0),this.wireframe===!0&&(n.wireframe=!0),this.wireframeLinewidth>1&&(n.wireframeLinewidth=this.wireframeLinewidth),this.wireframeLinecap!=="round"&&(n.wireframeLinecap=this.wireframeLinecap),this.wireframeLinejoin!=="round"&&(n.wireframeLinejoin=this.wireframeLinejoin),this.flatShading===!0&&(n.flatShading=!0),this.visible===!1&&(n.visible=!1),this.toneMapped===!1&&(n.toneMapped=!1),this.fog===!1&&(n.fog=!1),Object.keys(this.userData).length>0&&(n.userData=this.userData);function r(o){let c=[];for(let l in o){let u=o[l];delete u.metadata,c.push(u)}return c}if(t){let o=r(e.textures),c=r(e.images);o.length>0&&(n.textures=o),c.length>0&&(n.images=c)}return n}clone(){return new this.constructor().copy(this)}copy(e){this.name=e.name,this.blending=e.blending,this.side=e.side,this.vertexColors=e.vertexColors,this.opacity=e.opacity,this.transparent=e.transparent,this.blendSrc=e.blendSrc,this.blendDst=e.blendDst,this.blendEquation=e.blendEquation,this.blendSrcAlpha=e.blendSrcAlpha,this.blendDstAlpha=e.blendDstAlpha,this.blendEquationAlpha=e.blendEquationAlpha,this.blendColor.copy(e.blendColor),this.blendAlpha=e.blendAlpha,this.depthFunc=e.depthFunc,this.depthTest=e.depthTest,this.depthWrite=e.depthWrite,this.stencilWriteMask=e.stencilWriteMask,this.stencilFunc=e.stencilFunc,this.stencilRef=e.stencilRef,this.stencilFuncMask=e.stencilFuncMask,this.stencilFail=e.stencilFail,this.stencilZFail=e.stencilZFail,this.stencilZPass=e.stencilZPass,this.stencilWrite=e.stencilWrite;let t=e.clippingPlanes,n=null;if(t!==null){let r=t.length;n=new Array(r);for(let o=0;o!==r;++o)n[o]=t[o].clone()}return this.clippingPlanes=n,this.clipIntersection=e.clipIntersection,this.clipShadows=e.clipShadows,this.shadowSide=e.shadowSide,this.colorWrite=e.colorWrite,this.precision=e.precision,this.polygonOffset=e.polygonOffset,this.polygonOffsetFactor=e.polygonOffsetFactor,this.polygonOffsetUnits=e.polygonOffsetUnits,this.dithering=e.dithering,this.alphaTest=e.alphaTest,this.alphaHash=e.alphaHash,this.alphaToCoverage=e.alphaToCoverage,this.premultipliedAlpha=e.premultipliedAlpha,this.forceSinglePass=e.forceSinglePass,this.visible=e.visible,this.toneMapped=e.toneMapped,this.userData=JSON.parse(JSON.stringify(e.userData)),this}dispose(){this.dispatchEvent({type:"dispose"})}set needsUpdate(e){e===!0&&this.version++}},li=class extends Di{constructor(e){super(),this.isMeshBasicMaterial=!0,this.type="MeshBasicMaterial",this.color=new Je(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Sn,this.combine=Oc,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.specularMap=e.specularMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.combine=e.combine,this.reflectivity=e.reflectivity,this.refractionRatio=e.refractionRatio,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.fog=e.fog,this}};var Gt=new j,qa=new ft,nx=0,An=class{constructor(e,t,n=!1){if(Array.isArray(e))throw new TypeError("THREE.BufferAttribute: array should be a Typed Array.");this.isBufferAttribute=!0,Object.defineProperty(this,"id",{value:nx++}),this.name="",this.array=e,this.itemSize=t,this.count=e!==void 0?e.length/t:0,this.normalized=n,this.usage=Qh,this.updateRanges=[],this.gpuType=di,this.version=0}onUploadCallback(){}set needsUpdate(e){e===!0&&this.version++}setUsage(e){return this.usage=e,this}addUpdateRange(e,t){this.updateRanges.push({start:e,count:t})}clearUpdateRanges(){this.updateRanges.length=0}copy(e){return this.name=e.name,this.array=new e.array.constructor(e.array),this.itemSize=e.itemSize,this.count=e.count,this.normalized=e.normalized,this.usage=e.usage,this.gpuType=e.gpuType,this}copyAt(e,t,n){e*=this.itemSize,n*=t.itemSize;for(let r=0,o=this.itemSize;r<o;r++)this.array[e+r]=t.array[n+r];return this}copyArray(e){return this.array.set(e),this}applyMatrix3(e){if(this.itemSize===2)for(let t=0,n=this.count;t<n;t++)qa.fromBufferAttribute(this,t),qa.applyMatrix3(e),this.setXY(t,qa.x,qa.y);else if(this.itemSize===3)for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.applyMatrix3(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}applyMatrix4(e){for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.applyMatrix4(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}applyNormalMatrix(e){for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.applyNormalMatrix(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}transformDirection(e){for(let t=0,n=this.count;t<n;t++)Gt.fromBufferAttribute(this,t),Gt.transformDirection(e),this.setXYZ(t,Gt.x,Gt.y,Gt.z);return this}set(e,t=0){return this.array.set(e,t),this}getComponent(e,t){let n=this.array[e*this.itemSize+t];return this.normalized&&(n=uo(n,this.array)),n}setComponent(e,t,n){return this.normalized&&(n=Tn(n,this.array)),this.array[e*this.itemSize+t]=n,this}getX(e){let t=this.array[e*this.itemSize];return this.normalized&&(t=uo(t,this.array)),t}setX(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize]=t,this}getY(e){let t=this.array[e*this.itemSize+1];return this.normalized&&(t=uo(t,this.array)),t}setY(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize+1]=t,this}getZ(e){let t=this.array[e*this.itemSize+2];return this.normalized&&(t=uo(t,this.array)),t}setZ(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize+2]=t,this}getW(e){let t=this.array[e*this.itemSize+3];return this.normalized&&(t=uo(t,this.array)),t}setW(e,t){return this.normalized&&(t=Tn(t,this.array)),this.array[e*this.itemSize+3]=t,this}setXY(e,t,n){return e*=this.itemSize,this.normalized&&(t=Tn(t,this.array),n=Tn(n,this.array)),this.array[e+0]=t,this.array[e+1]=n,this}setXYZ(e,t,n,r){return e*=this.itemSize,this.normalized&&(t=Tn(t,this.array),n=Tn(n,this.array),r=Tn(r,this.array)),this.array[e+0]=t,this.array[e+1]=n,this.array[e+2]=r,this}setXYZW(e,t,n,r,o){return e*=this.itemSize,this.normalized&&(t=Tn(t,this.array),n=Tn(n,this.array),r=Tn(r,this.array),o=Tn(o,this.array)),this.array[e+0]=t,this.array[e+1]=n,this.array[e+2]=r,this.array[e+3]=o,this}onUpload(e){return this.onUploadCallback=e,this}clone(){return new this.constructor(this.array,this.itemSize).copy(this)}toJSON(){let e={itemSize:this.itemSize,type:this.array.constructor.name,array:Array.from(this.array),normalized:this.normalized};return this.name!==""&&(e.name=this.name),this.usage!==Qh&&(e.usage=this.usage),e}};var Ao=class extends An{constructor(e,t,n){super(new Uint16Array(e),t,n)}};var Co=class extends An{constructor(e,t,n){super(new Uint32Array(e),t,n)}};var lt=class extends An{constructor(e,t,n){super(new Float32Array(e),t,n)}},ix=0,Zn=new Dt,Wh=new an,Es=new j,kn=new Ii,go=new Ii,Jt=new j,zt=class i extends ji{constructor(){super(),this.isBufferGeometry=!0,Object.defineProperty(this,"id",{value:ix++}),this.uuid=Ko(),this.name="",this.type="BufferGeometry",this.index=null,this.indirect=null,this.attributes={},this.morphAttributes={},this.morphTargetsRelative=!1,this.groups=[],this.boundingBox=null,this.boundingSphere=null,this.drawRange={start:0,count:1/0},this.userData={}}getIndex(){return this.index}setIndex(e){return Array.isArray(e)?this.index=new(Tu(e)?Co:Ao)(e,1):this.index=e,this}setIndirect(e){return this.indirect=e,this}getIndirect(){return this.indirect}getAttribute(e){return this.attributes[e]}setAttribute(e,t){return this.attributes[e]=t,this}deleteAttribute(e){return delete this.attributes[e],this}hasAttribute(e){return this.attributes[e]!==void 0}addGroup(e,t,n=0){this.groups.push({start:e,count:t,materialIndex:n})}clearGroups(){this.groups=[]}setDrawRange(e,t){this.drawRange.start=e,this.drawRange.count=t}applyMatrix4(e){let t=this.attributes.position;t!==void 0&&(t.applyMatrix4(e),t.needsUpdate=!0);let n=this.attributes.normal;if(n!==void 0){let o=new ut().getNormalMatrix(e);n.applyNormalMatrix(o),n.needsUpdate=!0}let r=this.attributes.tangent;return r!==void 0&&(r.transformDirection(e),r.needsUpdate=!0),this.boundingBox!==null&&this.computeBoundingBox(),this.boundingSphere!==null&&this.computeBoundingSphere(),this}applyQuaternion(e){return Zn.makeRotationFromQuaternion(e),this.applyMatrix4(Zn),this}rotateX(e){return Zn.makeRotationX(e),this.applyMatrix4(Zn),this}rotateY(e){return Zn.makeRotationY(e),this.applyMatrix4(Zn),this}rotateZ(e){return Zn.makeRotationZ(e),this.applyMatrix4(Zn),this}translate(e,t,n){return Zn.makeTranslation(e,t,n),this.applyMatrix4(Zn),this}scale(e,t,n){return Zn.makeScale(e,t,n),this.applyMatrix4(Zn),this}lookAt(e){return Wh.lookAt(e),Wh.updateMatrix(),this.applyMatrix4(Wh.matrix),this}center(){return this.computeBoundingBox(),this.boundingBox.getCenter(Es).negate(),this.translate(Es.x,Es.y,Es.z),this}setFromPoints(e){let t=this.getAttribute("position");if(t===void 0){let n=[];for(let r=0,o=e.length;r<o;r++){let c=e[r];n.push(c.x,c.y,c.z||0)}this.setAttribute("position",new lt(n,3))}else{let n=Math.min(e.length,t.count);for(let r=0;r<n;r++){let o=e[r];t.setXYZ(r,o.x,o.y,o.z||0)}e.length>t.count&&console.warn("THREE.BufferGeometry: Buffer size too small for points data. Use .dispose() and create a new geometry."),t.needsUpdate=!0}return this}computeBoundingBox(){this.boundingBox===null&&(this.boundingBox=new Ii);let e=this.attributes.position,t=this.morphAttributes.position;if(e&&e.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingBox(): GLBufferAttribute requires a manual bounding box.",this),this.boundingBox.set(new j(-1/0,-1/0,-1/0),new j(1/0,1/0,1/0));return}if(e!==void 0){if(this.boundingBox.setFromBufferAttribute(e),t)for(let n=0,r=t.length;n<r;n++){let o=t[n];kn.setFromBufferAttribute(o),this.morphTargetsRelative?(Jt.addVectors(this.boundingBox.min,kn.min),this.boundingBox.expandByPoint(Jt),Jt.addVectors(this.boundingBox.max,kn.max),this.boundingBox.expandByPoint(Jt)):(this.boundingBox.expandByPoint(kn.min),this.boundingBox.expandByPoint(kn.max))}}else this.boundingBox.makeEmpty();(isNaN(this.boundingBox.min.x)||isNaN(this.boundingBox.min.y)||isNaN(this.boundingBox.min.z))&&console.error('THREE.BufferGeometry.computeBoundingBox(): Computed min/max have NaN values. The "position" attribute is likely to have NaN values.',this)}computeBoundingSphere(){this.boundingSphere===null&&(this.boundingSphere=new Ki);let e=this.attributes.position,t=this.morphAttributes.position;if(e&&e.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingSphere(): GLBufferAttribute requires a manual bounding sphere.",this),this.boundingSphere.set(new j,1/0);return}if(e){let n=this.boundingSphere.center;if(kn.setFromBufferAttribute(e),t)for(let o=0,c=t.length;o<c;o++){let l=t[o];go.setFromBufferAttribute(l),this.morphTargetsRelative?(Jt.addVectors(kn.min,go.min),kn.expandByPoint(Jt),Jt.addVectors(kn.max,go.max),kn.expandByPoint(Jt)):(kn.expandByPoint(go.min),kn.expandByPoint(go.max))}kn.getCenter(n);let r=0;for(let o=0,c=e.count;o<c;o++)Jt.fromBufferAttribute(e,o),r=Math.max(r,n.distanceToSquared(Jt));if(t)for(let o=0,c=t.length;o<c;o++){let l=t[o],u=this.morphTargetsRelative;for(let h=0,p=l.count;h<p;h++)Jt.fromBufferAttribute(l,h),u&&(Es.fromBufferAttribute(e,h),Jt.add(Es)),r=Math.max(r,n.distanceToSquared(Jt))}this.boundingSphere.radius=Math.sqrt(r),isNaN(this.boundingSphere.radius)&&console.error('THREE.BufferGeometry.computeBoundingSphere(): Computed radius is NaN. The "position" attribute is likely to have NaN values.',this)}}computeTangents(){let e=this.index,t=this.attributes;if(e===null||t.position===void 0||t.normal===void 0||t.uv===void 0){console.error("THREE.BufferGeometry: .computeTangents() failed. Missing required attributes (index, position, normal or uv)");return}let n=t.position,r=t.normal,o=t.uv;this.hasAttribute("tangent")===!1&&this.setAttribute("tangent",new An(new Float32Array(4*n.count),4));let c=this.getAttribute("tangent"),l=[],u=[];for(let F=0;F<n.count;F++)l[F]=new j,u[F]=new j;let h=new j,p=new j,d=new j,m=new ft,g=new ft,x=new ft,b=new j,y=new j;function v(F,R,A){h.fromBufferAttribute(n,F),p.fromBufferAttribute(n,R),d.fromBufferAttribute(n,A),m.fromBufferAttribute(o,F),g.fromBufferAttribute(o,R),x.fromBufferAttribute(o,A),p.sub(h),d.sub(h),g.sub(m),x.sub(m);let B=1/(g.x*x.y-x.x*g.y);isFinite(B)&&(b.copy(p).multiplyScalar(x.y).addScaledVector(d,-g.y).multiplyScalar(B),y.copy(d).multiplyScalar(g.x).addScaledVector(p,-x.x).multiplyScalar(B),l[F].add(b),l[R].add(b),l[A].add(b),u[F].add(y),u[R].add(y),u[A].add(y))}let T=this.groups;T.length===0&&(T=[{start:0,count:e.count}]);for(let F=0,R=T.length;F<R;++F){let A=T[F],B=A.start,N=A.count;for(let G=B,X=B+N;G<X;G+=3)v(e.getX(G+0),e.getX(G+1),e.getX(G+2))}let E=new j,M=new j,P=new j,C=new j;function O(F){P.fromBufferAttribute(r,F),C.copy(P);let R=l[F];E.copy(R),E.sub(P.multiplyScalar(P.dot(R))).normalize(),M.crossVectors(C,R);let B=M.dot(u[F])<0?-1:1;c.setXYZW(F,E.x,E.y,E.z,B)}for(let F=0,R=T.length;F<R;++F){let A=T[F],B=A.start,N=A.count;for(let G=B,X=B+N;G<X;G+=3)O(e.getX(G+0)),O(e.getX(G+1)),O(e.getX(G+2))}}computeVertexNormals(){let e=this.index,t=this.getAttribute("position");if(t!==void 0){let n=this.getAttribute("normal");if(n===void 0)n=new An(new Float32Array(t.count*3),3),this.setAttribute("normal",n);else for(let m=0,g=n.count;m<g;m++)n.setXYZ(m,0,0,0);let r=new j,o=new j,c=new j,l=new j,u=new j,h=new j,p=new j,d=new j;if(e)for(let m=0,g=e.count;m<g;m+=3){let x=e.getX(m+0),b=e.getX(m+1),y=e.getX(m+2);r.fromBufferAttribute(t,x),o.fromBufferAttribute(t,b),c.fromBufferAttribute(t,y),p.subVectors(c,o),d.subVectors(r,o),p.cross(d),l.fromBufferAttribute(n,x),u.fromBufferAttribute(n,b),h.fromBufferAttribute(n,y),l.add(p),u.add(p),h.add(p),n.setXYZ(x,l.x,l.y,l.z),n.setXYZ(b,u.x,u.y,u.z),n.setXYZ(y,h.x,h.y,h.z)}else for(let m=0,g=t.count;m<g;m+=3)r.fromBufferAttribute(t,m+0),o.fromBufferAttribute(t,m+1),c.fromBufferAttribute(t,m+2),p.subVectors(c,o),d.subVectors(r,o),p.cross(d),n.setXYZ(m+0,p.x,p.y,p.z),n.setXYZ(m+1,p.x,p.y,p.z),n.setXYZ(m+2,p.x,p.y,p.z);this.normalizeNormals(),n.needsUpdate=!0}}normalizeNormals(){let e=this.attributes.normal;for(let t=0,n=e.count;t<n;t++)Jt.fromBufferAttribute(e,t),Jt.normalize(),e.setXYZ(t,Jt.x,Jt.y,Jt.z)}toNonIndexed(){function e(l,u){let h=l.array,p=l.itemSize,d=l.normalized,m=new h.constructor(u.length*p),g=0,x=0;for(let b=0,y=u.length;b<y;b++){l.isInterleavedBufferAttribute?g=u[b]*l.data.stride+l.offset:g=u[b]*p;for(let v=0;v<p;v++)m[x++]=h[g++]}return new An(m,p,d)}if(this.index===null)return console.warn("THREE.BufferGeometry.toNonIndexed(): BufferGeometry is already non-indexed."),this;let t=new i,n=this.index.array,r=this.attributes;for(let l in r){let u=r[l],h=e(u,n);t.setAttribute(l,h)}let o=this.morphAttributes;for(let l in o){let u=[],h=o[l];for(let p=0,d=h.length;p<d;p++){let m=h[p],g=e(m,n);u.push(g)}t.morphAttributes[l]=u}t.morphTargetsRelative=this.morphTargetsRelative;let c=this.groups;for(let l=0,u=c.length;l<u;l++){let h=c[l];t.addGroup(h.start,h.count,h.materialIndex)}return t}toJSON(){let e={metadata:{version:4.7,type:"BufferGeometry",generator:"BufferGeometry.toJSON"}};if(e.uuid=this.uuid,e.type=this.type,this.name!==""&&(e.name=this.name),Object.keys(this.userData).length>0&&(e.userData=this.userData),this.parameters!==void 0){let u=this.parameters;for(let h in u)u[h]!==void 0&&(e[h]=u[h]);return e}e.data={attributes:{}};let t=this.index;t!==null&&(e.data.index={type:t.array.constructor.name,array:Array.prototype.slice.call(t.array)});let n=this.attributes;for(let u in n){let h=n[u];e.data.attributes[u]=h.toJSON(e.data)}let r={},o=!1;for(let u in this.morphAttributes){let h=this.morphAttributes[u],p=[];for(let d=0,m=h.length;d<m;d++){let g=h[d];p.push(g.toJSON(e.data))}p.length>0&&(r[u]=p,o=!0)}o&&(e.data.morphAttributes=r,e.data.morphTargetsRelative=this.morphTargetsRelative);let c=this.groups;c.length>0&&(e.data.groups=JSON.parse(JSON.stringify(c)));let l=this.boundingSphere;return l!==null&&(e.data.boundingSphere=l.toJSON()),e}clone(){return new this.constructor().copy(this)}copy(e){this.index=null,this.attributes={},this.morphAttributes={},this.groups=[],this.boundingBox=null,this.boundingSphere=null;let t={};this.name=e.name;let n=e.index;n!==null&&this.setIndex(n.clone());let r=e.attributes;for(let h in r){let p=r[h];this.setAttribute(h,p.clone(t))}let o=e.morphAttributes;for(let h in o){let p=[],d=o[h];for(let m=0,g=d.length;m<g;m++)p.push(d[m].clone(t));this.morphAttributes[h]=p}this.morphTargetsRelative=e.morphTargetsRelative;let c=e.groups;for(let h=0,p=c.length;h<p;h++){let d=c[h];this.addGroup(d.start,d.count,d.materialIndex)}let l=e.boundingBox;l!==null&&(this.boundingBox=l.clone());let u=e.boundingSphere;return u!==null&&(this.boundingSphere=u.clone()),this.drawRange.start=e.drawRange.start,this.drawRange.count=e.drawRange.count,this.userData=e.userData,this}dispose(){this.dispatchEvent({type:"dispose"})}},Xd=new Dt,kr=new Eo,$a=new Ki,qd=new j,Ya=new j,Za=new j,Ja=new j,Xh=new j,ja=new j,$d=new j,Ka=new j,kt=class extends an{constructor(e=new zt,t=new li){super(),this.isMesh=!0,this.type="Mesh",this.geometry=e,this.material=t,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.count=1,this.updateMorphTargets()}copy(e,t){return super.copy(e,t),e.morphTargetInfluences!==void 0&&(this.morphTargetInfluences=e.morphTargetInfluences.slice()),e.morphTargetDictionary!==void 0&&(this.morphTargetDictionary=Object.assign({},e.morphTargetDictionary)),this.material=Array.isArray(e.material)?e.material.slice():e.material,this.geometry=e.geometry,this}updateMorphTargets(){let t=this.geometry.morphAttributes,n=Object.keys(t);if(n.length>0){let r=t[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let o=0,c=r.length;o<c;o++){let l=r[o].name||String(o);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=o}}}}getVertexPosition(e,t){let n=this.geometry,r=n.attributes.position,o=n.morphAttributes.position,c=n.morphTargetsRelative;t.fromBufferAttribute(r,e);let l=this.morphTargetInfluences;if(o&&l){ja.set(0,0,0);for(let u=0,h=o.length;u<h;u++){let p=l[u],d=o[u];p!==0&&(Xh.fromBufferAttribute(d,e),c?ja.addScaledVector(Xh,p):ja.addScaledVector(Xh.sub(t),p))}t.add(ja)}return t}raycast(e,t){let n=this.geometry,r=this.material,o=this.matrixWorld;r!==void 0&&(n.boundingSphere===null&&n.computeBoundingSphere(),$a.copy(n.boundingSphere),$a.applyMatrix4(o),kr.copy(e.ray).recast(e.near),!($a.containsPoint(kr.origin)===!1&&(kr.intersectSphere($a,qd)===null||kr.origin.distanceToSquared(qd)>(e.far-e.near)**2))&&(Xd.copy(o).invert(),kr.copy(e.ray).applyMatrix4(Xd),!(n.boundingBox!==null&&kr.intersectsBox(n.boundingBox)===!1)&&this._computeIntersections(e,t,kr)))}_computeIntersections(e,t,n){let r,o=this.geometry,c=this.material,l=o.index,u=o.attributes.position,h=o.attributes.uv,p=o.attributes.uv1,d=o.attributes.normal,m=o.groups,g=o.drawRange;if(l!==null)if(Array.isArray(c))for(let x=0,b=m.length;x<b;x++){let y=m[x],v=c[y.materialIndex],T=Math.max(y.start,g.start),E=Math.min(l.count,Math.min(y.start+y.count,g.start+g.count));for(let M=T,P=E;M<P;M+=3){let C=l.getX(M),O=l.getX(M+1),F=l.getX(M+2);r=Qa(this,v,e,n,h,p,d,C,O,F),r&&(r.faceIndex=Math.floor(M/3),r.face.materialIndex=y.materialIndex,t.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(l.count,g.start+g.count);for(let y=x,v=b;y<v;y+=3){let T=l.getX(y),E=l.getX(y+1),M=l.getX(y+2);r=Qa(this,c,e,n,h,p,d,T,E,M),r&&(r.faceIndex=Math.floor(y/3),t.push(r))}}else if(u!==void 0)if(Array.isArray(c))for(let x=0,b=m.length;x<b;x++){let y=m[x],v=c[y.materialIndex],T=Math.max(y.start,g.start),E=Math.min(u.count,Math.min(y.start+y.count,g.start+g.count));for(let M=T,P=E;M<P;M+=3){let C=M,O=M+1,F=M+2;r=Qa(this,v,e,n,h,p,d,C,O,F),r&&(r.faceIndex=Math.floor(M/3),r.face.materialIndex=y.materialIndex,t.push(r))}}else{let x=Math.max(0,g.start),b=Math.min(u.count,g.start+g.count);for(let y=x,v=b;y<v;y+=3){let T=y,E=y+1,M=y+2;r=Qa(this,c,e,n,h,p,d,T,E,M),r&&(r.faceIndex=Math.floor(y/3),t.push(r))}}}};function rx(i,e,t,n,r,o,c,l){let u;if(e.side===cn?u=n.intersectTriangle(c,o,r,!0,l):u=n.intersectTriangle(r,o,c,e.side===ci,l),u===null)return null;Ka.copy(l),Ka.applyMatrix4(i.matrixWorld);let h=t.ray.origin.distanceTo(Ka);return h<t.near||h>t.far?null:{distance:h,point:Ka.clone(),object:i}}function Qa(i,e,t,n,r,o,c,l,u,h){i.getVertexPosition(l,Ya),i.getVertexPosition(u,Za),i.getVertexPosition(h,Ja);let p=rx(i,e,t,n,Ya,Za,Ja,$d);if(p){let d=new j;pr.getBarycoord($d,Ya,Za,Ja,d),r&&(p.uv=pr.getInterpolatedAttribute(r,l,u,h,d,new ft)),o&&(p.uv1=pr.getInterpolatedAttribute(o,l,u,h,d,new ft)),c&&(p.normal=pr.getInterpolatedAttribute(c,l,u,h,d,new j),p.normal.dot(n.direction)>0&&p.normal.multiplyScalar(-1));let m={a:l,b:u,c:h,normal:new j,materialIndex:0};pr.getNormal(Ya,Za,Ja,m.normal),p.face=m,p.barycoord=d}return p}var _r=class i extends zt{constructor(e=1,t=1,n=1,r=1,o=1,c=1){super(),this.type="BoxGeometry",this.parameters={width:e,height:t,depth:n,widthSegments:r,heightSegments:o,depthSegments:c};let l=this;r=Math.floor(r),o=Math.floor(o),c=Math.floor(c);let u=[],h=[],p=[],d=[],m=0,g=0;x("z","y","x",-1,-1,n,t,e,c,o,0),x("z","y","x",1,-1,n,t,-e,c,o,1),x("x","z","y",1,1,e,n,t,r,c,2),x("x","z","y",1,-1,e,n,-t,r,c,3),x("x","y","z",1,-1,e,t,n,r,o,4),x("x","y","z",-1,-1,e,t,-n,r,o,5),this.setIndex(u),this.setAttribute("position",new lt(h,3)),this.setAttribute("normal",new lt(p,3)),this.setAttribute("uv",new lt(d,2));function x(b,y,v,T,E,M,P,C,O,F,R){let A=M/O,B=P/F,N=M/2,G=P/2,X=C/2,Y=O+1,q=F+1,$=0,H=0,K=new j;for(let re=0;re<q;re++){let ge=re*B-G;for(let Ne=0;Ne<Y;Ne++){let qe=Ne*A-N;K[b]=qe*T,K[y]=ge*E,K[v]=X,h.push(K.x,K.y,K.z),K[b]=0,K[y]=0,K[v]=C>0?1:-1,p.push(K.x,K.y,K.z),d.push(Ne/O),d.push(1-re/F),$+=1}}for(let re=0;re<F;re++)for(let ge=0;ge<O;ge++){let Ne=m+ge+Y*re,qe=m+ge+Y*(re+1),ot=m+(ge+1)+Y*(re+1),et=m+(ge+1)+Y*re;u.push(Ne,qe,et),u.push(qe,ot,et),H+=6}l.addGroup(g,H,R),g+=H,m+=$}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.width,e.height,e.depth,e.widthSegments,e.heightSegments,e.depthSegments)}};function Yr(i){let e={};for(let t in i){e[t]={};for(let n in i[t]){let r=i[t][n];r&&(r.isColor||r.isMatrix3||r.isMatrix4||r.isVector2||r.isVector3||r.isVector4||r.isTexture||r.isQuaternion)?r.isRenderTargetTexture?(console.warn("UniformsUtils: Textures of render targets cannot be cloned via cloneUniforms() or mergeUniforms()."),e[t][n]=null):e[t][n]=r.clone():Array.isArray(r)?e[t][n]=r.slice():e[t][n]=r}}return e}function mn(i){let e={};for(let t=0;t<i.length;t++){let n=Yr(i[t]);for(let r in n)e[r]=n[r]}return e}function sx(i){let e=[];for(let t=0;t<i.length;t++)e.push(i[t].clone());return e}function Au(i){let e=i.getRenderTarget();return e===null?i.outputColorSpace:e.isXRRenderTarget===!0?e.texture.colorSpace:bt.workingColorSpace}var $p={clone:Yr,merge:mn},ox=`void main() {
	gl_Position = projectionMatrix * modelViewMatrix * vec4( position, 1.0 );
}`,ax=`void main() {
	gl_FragColor = vec4( 1.0, 0.0, 0.0, 1.0 );
}`,hi=class extends Di{constructor(e){super(),this.isShaderMaterial=!0,this.type="ShaderMaterial",this.defines={},this.uniforms={},this.uniformsGroups=[],this.vertexShader=ox,this.fragmentShader=ax,this.linewidth=1,this.wireframe=!1,this.wireframeLinewidth=1,this.fog=!1,this.lights=!1,this.clipping=!1,this.forceSinglePass=!0,this.extensions={clipCullDistance:!1,multiDraw:!1},this.defaultAttributeValues={color:[1,1,1],uv:[0,0],uv1:[0,0]},this.index0AttributeName=void 0,this.uniformsNeedUpdate=!1,this.glslVersion=null,e!==void 0&&this.setValues(e)}copy(e){return super.copy(e),this.fragmentShader=e.fragmentShader,this.vertexShader=e.vertexShader,this.uniforms=Yr(e.uniforms),this.uniformsGroups=sx(e.uniformsGroups),this.defines=Object.assign({},e.defines),this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.fog=e.fog,this.lights=e.lights,this.clipping=e.clipping,this.extensions=Object.assign({},e.extensions),this.glslVersion=e.glslVersion,this}toJSON(e){let t=super.toJSON(e);t.glslVersion=this.glslVersion,t.uniforms={};for(let r in this.uniforms){let c=this.uniforms[r].value;c&&c.isTexture?t.uniforms[r]={type:"t",value:c.toJSON(e).uuid}:c&&c.isColor?t.uniforms[r]={type:"c",value:c.getHex()}:c&&c.isVector2?t.uniforms[r]={type:"v2",value:c.toArray()}:c&&c.isVector3?t.uniforms[r]={type:"v3",value:c.toArray()}:c&&c.isVector4?t.uniforms[r]={type:"v4",value:c.toArray()}:c&&c.isMatrix3?t.uniforms[r]={type:"m3",value:c.toArray()}:c&&c.isMatrix4?t.uniforms[r]={type:"m4",value:c.toArray()}:t.uniforms[r]={value:c}}Object.keys(this.defines).length>0&&(t.defines=this.defines),t.vertexShader=this.vertexShader,t.fragmentShader=this.fragmentShader,t.lights=this.lights,t.clipping=this.clipping;let n={};for(let r in this.extensions)this.extensions[r]===!0&&(n[r]=!0);return Object.keys(n).length>0&&(t.extensions=n),t}},Ro=class extends an{constructor(){super(),this.isCamera=!0,this.type="Camera",this.matrixWorldInverse=new Dt,this.projectionMatrix=new Dt,this.projectionMatrixInverse=new Dt,this.coordinateSystem=oi,this._reversedDepth=!1}get reversedDepth(){return this._reversedDepth}copy(e,t){return super.copy(e,t),this.matrixWorldInverse.copy(e.matrixWorldInverse),this.projectionMatrix.copy(e.projectionMatrix),this.projectionMatrixInverse.copy(e.projectionMatrixInverse),this.coordinateSystem=e.coordinateSystem,this}getWorldDirection(e){return super.getWorldDirection(e).negate()}updateMatrixWorld(e){super.updateMatrixWorld(e),this.matrixWorldInverse.copy(this.matrixWorld).invert()}updateWorldMatrix(e,t){super.updateWorldMatrix(e,t),this.matrixWorldInverse.copy(this.matrixWorld).invert()}clone(){return new this.constructor().copy(this)}},dr=new j,Yd=new ft,Zd=new ft,yn=class extends Ro{constructor(e=50,t=1,n=.1,r=2e3){super(),this.isPerspectiveCamera=!0,this.type="PerspectiveCamera",this.fov=e,this.zoom=1,this.near=n,this.far=r,this.focus=10,this.aspect=t,this.view=null,this.filmGauge=35,this.filmOffset=0,this.updateProjectionMatrix()}copy(e,t){return super.copy(e,t),this.fov=e.fov,this.zoom=e.zoom,this.near=e.near,this.far=e.far,this.focus=e.focus,this.aspect=e.aspect,this.view=e.view===null?null:Object.assign({},e.view),this.filmGauge=e.filmGauge,this.filmOffset=e.filmOffset,this}setFocalLength(e){let t=.5*this.getFilmHeight()/e;this.fov=hc*2*Math.atan(t),this.updateProjectionMatrix()}getFocalLength(){let e=Math.tan(wh*.5*this.fov);return .5*this.getFilmHeight()/e}getEffectiveFOV(){return hc*2*Math.atan(Math.tan(wh*.5*this.fov)/this.zoom)}getFilmWidth(){return this.filmGauge*Math.min(this.aspect,1)}getFilmHeight(){return this.filmGauge/Math.max(this.aspect,1)}getViewBounds(e,t,n){dr.set(-1,-1,.5).applyMatrix4(this.projectionMatrixInverse),t.set(dr.x,dr.y).multiplyScalar(-e/dr.z),dr.set(1,1,.5).applyMatrix4(this.projectionMatrixInverse),n.set(dr.x,dr.y).multiplyScalar(-e/dr.z)}getViewSize(e,t){return this.getViewBounds(e,Yd,Zd),t.subVectors(Zd,Yd)}setViewOffset(e,t,n,r,o,c){this.aspect=e/t,this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=e,this.view.fullHeight=t,this.view.offsetX=n,this.view.offsetY=r,this.view.width=o,this.view.height=c,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let e=this.near,t=e*Math.tan(wh*.5*this.fov)/this.zoom,n=2*t,r=this.aspect*n,o=-.5*r,c=this.view;if(this.view!==null&&this.view.enabled){let u=c.fullWidth,h=c.fullHeight;o+=c.offsetX*r/u,t-=c.offsetY*n/h,r*=c.width/u,n*=c.height/h}let l=this.filmOffset;l!==0&&(o+=e*l/this.getFilmWidth()),this.projectionMatrix.makePerspective(o,o+r,t,t-n,e,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(e){let t=super.toJSON(e);return t.object.fov=this.fov,t.object.zoom=this.zoom,t.object.near=this.near,t.object.far=this.far,t.object.focus=this.focus,t.object.aspect=this.aspect,this.view!==null&&(t.object.view=Object.assign({},this.view)),t.object.filmGauge=this.filmGauge,t.object.filmOffset=this.filmOffset,t}},Ts=-90,As=1,pc=class extends an{constructor(e,t,n){super(),this.type="CubeCamera",this.renderTarget=n,this.coordinateSystem=null,this.activeMipmapLevel=0;let r=new yn(Ts,As,e,t);r.layers=this.layers,this.add(r);let o=new yn(Ts,As,e,t);o.layers=this.layers,this.add(o);let c=new yn(Ts,As,e,t);c.layers=this.layers,this.add(c);let l=new yn(Ts,As,e,t);l.layers=this.layers,this.add(l);let u=new yn(Ts,As,e,t);u.layers=this.layers,this.add(u);let h=new yn(Ts,As,e,t);h.layers=this.layers,this.add(h)}updateCoordinateSystem(){let e=this.coordinateSystem,t=this.children.concat(),[n,r,o,c,l,u]=t;for(let h of t)this.remove(h);if(e===oi)n.up.set(0,1,0),n.lookAt(1,0,0),r.up.set(0,1,0),r.lookAt(-1,0,0),o.up.set(0,0,-1),o.lookAt(0,1,0),c.up.set(0,0,1),c.lookAt(0,-1,0),l.up.set(0,1,0),l.lookAt(0,0,1),u.up.set(0,1,0),u.lookAt(0,0,-1);else if(e===bo)n.up.set(0,-1,0),n.lookAt(-1,0,0),r.up.set(0,-1,0),r.lookAt(1,0,0),o.up.set(0,0,1),o.lookAt(0,1,0),c.up.set(0,0,-1),c.lookAt(0,-1,0),l.up.set(0,-1,0),l.lookAt(0,0,1),u.up.set(0,-1,0),u.lookAt(0,0,-1);else throw new Error("THREE.CubeCamera.updateCoordinateSystem(): Invalid coordinate system: "+e);for(let h of t)this.add(h),h.updateMatrixWorld()}update(e,t){this.parent===null&&this.updateMatrixWorld();let{renderTarget:n,activeMipmapLevel:r}=this;this.coordinateSystem!==e.coordinateSystem&&(this.coordinateSystem=e.coordinateSystem,this.updateCoordinateSystem());let[o,c,l,u,h,p]=this.children,d=e.getRenderTarget(),m=e.getActiveCubeFace(),g=e.getActiveMipmapLevel(),x=e.xr.enabled;e.xr.enabled=!1;let b=n.texture.generateMipmaps;n.texture.generateMipmaps=!1,e.setRenderTarget(n,0,r),e.render(t,o),e.setRenderTarget(n,1,r),e.render(t,c),e.setRenderTarget(n,2,r),e.render(t,l),e.setRenderTarget(n,3,r),e.render(t,u),e.setRenderTarget(n,4,r),e.render(t,h),n.texture.generateMipmaps=b,e.setRenderTarget(n,5,r),e.render(t,p),e.setRenderTarget(d,m,g),e.xr.enabled=x,n.texture.needsPMREMUpdate=!0}},Po=class extends xn{constructor(e=[],t=qr,n,r,o,c,l,u,h,p){super(e,t,n,r,o,c,l,u,h,p),this.isCubeTexture=!0,this.flipY=!1}get images(){return this.image}set images(e){this.image=e}},mc=class extends Pi{constructor(e=1,t={}){super(e,e,t),this.isWebGLCubeRenderTarget=!0;let n={width:e,height:e,depth:1},r=[n,n,n,n,n,n];this.texture=new Po(r),this._setTextureOptions(t),this.texture.isRenderTargetTexture=!0}fromEquirectangularTexture(e,t){this.texture.type=t.type,this.texture.colorSpace=t.colorSpace,this.texture.generateMipmaps=t.generateMipmaps,this.texture.minFilter=t.minFilter,this.texture.magFilter=t.magFilter;let n={uniforms:{tEquirect:{value:null}},vertexShader:`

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
			`},r=new _r(5,5,5),o=new hi({name:"CubemapFromEquirect",uniforms:Yr(n.uniforms),vertexShader:n.vertexShader,fragmentShader:n.fragmentShader,side:cn,blending:Qi});o.uniforms.tEquirect.value=t;let c=new kt(r,o),l=t.minFilter;return t.minFilter===Li&&(t.minFilter=Bn),new pc(1,10,this).update(e,c),t.minFilter=l,c.geometry.dispose(),c.material.dispose(),this}clear(e,t=!0,n=!0,r=!0){let o=e.getRenderTarget();for(let c=0;c<6;c++)e.setRenderTarget(this,c),e.clear(t,n,r);e.setRenderTarget(o)}},ai=class extends an{constructor(){super(),this.isGroup=!0,this.type="Group"}},cx={type:"move"},Ls=class{constructor(){this._targetRay=null,this._grip=null,this._hand=null}getHandSpace(){return this._hand===null&&(this._hand=new ai,this._hand.matrixAutoUpdate=!1,this._hand.visible=!1,this._hand.joints={},this._hand.inputState={pinching:!1}),this._hand}getTargetRaySpace(){return this._targetRay===null&&(this._targetRay=new ai,this._targetRay.matrixAutoUpdate=!1,this._targetRay.visible=!1,this._targetRay.hasLinearVelocity=!1,this._targetRay.linearVelocity=new j,this._targetRay.hasAngularVelocity=!1,this._targetRay.angularVelocity=new j),this._targetRay}getGripSpace(){return this._grip===null&&(this._grip=new ai,this._grip.matrixAutoUpdate=!1,this._grip.visible=!1,this._grip.hasLinearVelocity=!1,this._grip.linearVelocity=new j,this._grip.hasAngularVelocity=!1,this._grip.angularVelocity=new j),this._grip}dispatchEvent(e){return this._targetRay!==null&&this._targetRay.dispatchEvent(e),this._grip!==null&&this._grip.dispatchEvent(e),this._hand!==null&&this._hand.dispatchEvent(e),this}connect(e){if(e&&e.hand){let t=this._hand;if(t)for(let n of e.hand.values())this._getHandJoint(t,n)}return this.dispatchEvent({type:"connected",data:e}),this}disconnect(e){return this.dispatchEvent({type:"disconnected",data:e}),this._targetRay!==null&&(this._targetRay.visible=!1),this._grip!==null&&(this._grip.visible=!1),this._hand!==null&&(this._hand.visible=!1),this}update(e,t,n){let r=null,o=null,c=null,l=this._targetRay,u=this._grip,h=this._hand;if(e&&t.session.visibilityState!=="visible-blurred"){if(h&&e.hand){c=!0;for(let b of e.hand.values()){let y=t.getJointPose(b,n),v=this._getHandJoint(h,b);y!==null&&(v.matrix.fromArray(y.transform.matrix),v.matrix.decompose(v.position,v.rotation,v.scale),v.matrixWorldNeedsUpdate=!0,v.jointRadius=y.radius),v.visible=y!==null}let p=h.joints["index-finger-tip"],d=h.joints["thumb-tip"],m=p.position.distanceTo(d.position),g=.02,x=.005;h.inputState.pinching&&m>g+x?(h.inputState.pinching=!1,this.dispatchEvent({type:"pinchend",handedness:e.handedness,target:this})):!h.inputState.pinching&&m<=g-x&&(h.inputState.pinching=!0,this.dispatchEvent({type:"pinchstart",handedness:e.handedness,target:this}))}else u!==null&&e.gripSpace&&(o=t.getPose(e.gripSpace,n),o!==null&&(u.matrix.fromArray(o.transform.matrix),u.matrix.decompose(u.position,u.rotation,u.scale),u.matrixWorldNeedsUpdate=!0,o.linearVelocity?(u.hasLinearVelocity=!0,u.linearVelocity.copy(o.linearVelocity)):u.hasLinearVelocity=!1,o.angularVelocity?(u.hasAngularVelocity=!0,u.angularVelocity.copy(o.angularVelocity)):u.hasAngularVelocity=!1));l!==null&&(r=t.getPose(e.targetRaySpace,n),r===null&&o!==null&&(r=o),r!==null&&(l.matrix.fromArray(r.transform.matrix),l.matrix.decompose(l.position,l.rotation,l.scale),l.matrixWorldNeedsUpdate=!0,r.linearVelocity?(l.hasLinearVelocity=!0,l.linearVelocity.copy(r.linearVelocity)):l.hasLinearVelocity=!1,r.angularVelocity?(l.hasAngularVelocity=!0,l.angularVelocity.copy(r.angularVelocity)):l.hasAngularVelocity=!1,this.dispatchEvent(cx)))}return l!==null&&(l.visible=r!==null),u!==null&&(u.visible=o!==null),h!==null&&(h.visible=c!==null),this}_getHandJoint(e,t){if(e.joints[t.jointName]===void 0){let n=new ai;n.matrixAutoUpdate=!1,n.visible=!1,e.joints[t.jointName]=n,e.add(n)}return e.joints[t.jointName]}},Io=class i{constructor(e,t=25e-5){this.isFogExp2=!0,this.name="",this.color=new Je(e),this.density=t}clone(){return new i(this.color,this.density)}toJSON(){return{type:"FogExp2",name:this.name,color:this.color.getHex(),density:this.density}}};var eu=class extends an{constructor(){super(),this.isScene=!0,this.type="Scene",this.background=null,this.environment=null,this.fog=null,this.backgroundBlurriness=0,this.backgroundIntensity=1,this.backgroundRotation=new Sn,this.environmentIntensity=1,this.environmentRotation=new Sn,this.overrideMaterial=null,typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}copy(e,t){return super.copy(e,t),e.background!==null&&(this.background=e.background.clone()),e.environment!==null&&(this.environment=e.environment.clone()),e.fog!==null&&(this.fog=e.fog.clone()),this.backgroundBlurriness=e.backgroundBlurriness,this.backgroundIntensity=e.backgroundIntensity,this.backgroundRotation.copy(e.backgroundRotation),this.environmentIntensity=e.environmentIntensity,this.environmentRotation.copy(e.environmentRotation),e.overrideMaterial!==null&&(this.overrideMaterial=e.overrideMaterial.clone()),this.matrixAutoUpdate=e.matrixAutoUpdate,this}toJSON(e){let t=super.toJSON(e);return this.fog!==null&&(t.object.fog=this.fog.toJSON()),this.backgroundBlurriness>0&&(t.object.backgroundBlurriness=this.backgroundBlurriness),this.backgroundIntensity!==1&&(t.object.backgroundIntensity=this.backgroundIntensity),t.object.backgroundRotation=this.backgroundRotation.toArray(),this.environmentIntensity!==1&&(t.object.environmentIntensity=this.environmentIntensity),t.object.environmentRotation=this.environmentRotation.toArray(),t}};var Us=class extends xn{constructor(e=null,t=1,n=1,r,o,c,l,u,h=Cn,p=Cn,d,m){super(null,c,l,u,h,p,r,o,d,m),this.isDataTexture=!0,this.image={data:e,width:t,height:n},this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}};var Do=class extends An{constructor(e,t,n,r=1){super(e,t,n),this.isInstancedBufferAttribute=!0,this.meshPerAttribute=r}copy(e){return super.copy(e),this.meshPerAttribute=e.meshPerAttribute,this}toJSON(){let e=super.toJSON();return e.meshPerAttribute=this.meshPerAttribute,e.isInstancedBufferAttribute=!0,e}},Cs=new Dt,Jd=new Dt,ec=[],jd=new Ii,lx=new Dt,_o=new kt,vo=new Ki,Fo=class extends kt{constructor(e,t,n){super(e,t),this.isInstancedMesh=!0,this.instanceMatrix=new Do(new Float32Array(n*16),16),this.instanceColor=null,this.morphTexture=null,this.count=n,this.boundingBox=null,this.boundingSphere=null;for(let r=0;r<n;r++)this.setMatrixAt(r,lx)}computeBoundingBox(){let e=this.geometry,t=this.count;this.boundingBox===null&&(this.boundingBox=new Ii),e.boundingBox===null&&e.computeBoundingBox(),this.boundingBox.makeEmpty();for(let n=0;n<t;n++)this.getMatrixAt(n,Cs),jd.copy(e.boundingBox).applyMatrix4(Cs),this.boundingBox.union(jd)}computeBoundingSphere(){let e=this.geometry,t=this.count;this.boundingSphere===null&&(this.boundingSphere=new Ki),e.boundingSphere===null&&e.computeBoundingSphere(),this.boundingSphere.makeEmpty();for(let n=0;n<t;n++)this.getMatrixAt(n,Cs),vo.copy(e.boundingSphere).applyMatrix4(Cs),this.boundingSphere.union(vo)}copy(e,t){return super.copy(e,t),this.instanceMatrix.copy(e.instanceMatrix),e.morphTexture!==null&&(this.morphTexture=e.morphTexture.clone()),e.instanceColor!==null&&(this.instanceColor=e.instanceColor.clone()),this.count=e.count,e.boundingBox!==null&&(this.boundingBox=e.boundingBox.clone()),e.boundingSphere!==null&&(this.boundingSphere=e.boundingSphere.clone()),this}getColorAt(e,t){t.fromArray(this.instanceColor.array,e*3)}getMatrixAt(e,t){t.fromArray(this.instanceMatrix.array,e*16)}getMorphAt(e,t){let n=t.morphTargetInfluences,r=this.morphTexture.source.data.data,o=n.length+1,c=e*o+1;for(let l=0;l<n.length;l++)n[l]=r[c+l]}raycast(e,t){let n=this.matrixWorld,r=this.count;if(_o.geometry=this.geometry,_o.material=this.material,_o.material!==void 0&&(this.boundingSphere===null&&this.computeBoundingSphere(),vo.copy(this.boundingSphere),vo.applyMatrix4(n),e.ray.intersectsSphere(vo)!==!1))for(let o=0;o<r;o++){this.getMatrixAt(o,Cs),Jd.multiplyMatrices(n,Cs),_o.matrixWorld=Jd,_o.raycast(e,ec);for(let c=0,l=ec.length;c<l;c++){let u=ec[c];u.instanceId=o,u.object=this,t.push(u)}ec.length=0}}setColorAt(e,t){this.instanceColor===null&&(this.instanceColor=new Do(new Float32Array(this.instanceMatrix.count*3).fill(1),3)),t.toArray(this.instanceColor.array,e*3)}setMatrixAt(e,t){t.toArray(this.instanceMatrix.array,e*16)}setMorphAt(e,t){let n=t.morphTargetInfluences,r=n.length+1;this.morphTexture===null&&(this.morphTexture=new Us(new Float32Array(r*this.count),r,this.count,Wc,di));let o=this.morphTexture.source.data.data,c=0;for(let h=0;h<n.length;h++)c+=n[h];let l=this.geometry.morphTargetsRelative?1:1-c,u=r*e;o[u]=l,o.set(n,u+1)}updateMorphTargets(){}dispose(){this.dispatchEvent({type:"dispose"}),this.morphTexture!==null&&(this.morphTexture.dispose(),this.morphTexture=null)}},qh=new j,hx=new j,ux=new ut,Ri=class{constructor(e=new j(1,0,0),t=0){this.isPlane=!0,this.normal=e,this.constant=t}set(e,t){return this.normal.copy(e),this.constant=t,this}setComponents(e,t,n,r){return this.normal.set(e,t,n),this.constant=r,this}setFromNormalAndCoplanarPoint(e,t){return this.normal.copy(e),this.constant=-t.dot(this.normal),this}setFromCoplanarPoints(e,t,n){let r=qh.subVectors(n,t).cross(hx.subVectors(e,t)).normalize();return this.setFromNormalAndCoplanarPoint(r,e),this}copy(e){return this.normal.copy(e.normal),this.constant=e.constant,this}normalize(){let e=1/this.normal.length();return this.normal.multiplyScalar(e),this.constant*=e,this}negate(){return this.constant*=-1,this.normal.negate(),this}distanceToPoint(e){return this.normal.dot(e)+this.constant}distanceToSphere(e){return this.distanceToPoint(e.center)-e.radius}projectPoint(e,t){return t.copy(e).addScaledVector(this.normal,-this.distanceToPoint(e))}intersectLine(e,t){let n=e.delta(qh),r=this.normal.dot(n);if(r===0)return this.distanceToPoint(e.start)===0?t.copy(e.start):null;let o=-(e.start.dot(this.normal)+this.constant)/r;return o<0||o>1?null:t.copy(e.start).addScaledVector(n,o)}intersectsLine(e){let t=this.distanceToPoint(e.start),n=this.distanceToPoint(e.end);return t<0&&n>0||n<0&&t>0}intersectsBox(e){return e.intersectsPlane(this)}intersectsSphere(e){return e.intersectsPlane(this)}coplanarPoint(e){return e.copy(this.normal).multiplyScalar(-this.constant)}applyMatrix4(e,t){let n=t||ux.getNormalMatrix(e),r=this.coplanarPoint(qh).applyMatrix4(e),o=this.normal.applyMatrix3(n).normalize();return this.constant=-r.dot(o),this}translate(e){return this.constant-=e.dot(this.normal),this}equals(e){return e.normal.equals(this.normal)&&e.constant===this.constant}clone(){return new this.constructor().copy(this)}},Br=new Ki,fx=new ft(.5,.5),tc=new j,Ns=class{constructor(e=new Ri,t=new Ri,n=new Ri,r=new Ri,o=new Ri,c=new Ri){this.planes=[e,t,n,r,o,c]}set(e,t,n,r,o,c){let l=this.planes;return l[0].copy(e),l[1].copy(t),l[2].copy(n),l[3].copy(r),l[4].copy(o),l[5].copy(c),this}copy(e){let t=this.planes;for(let n=0;n<6;n++)t[n].copy(e.planes[n]);return this}setFromProjectionMatrix(e,t=oi,n=!1){let r=this.planes,o=e.elements,c=o[0],l=o[1],u=o[2],h=o[3],p=o[4],d=o[5],m=o[6],g=o[7],x=o[8],b=o[9],y=o[10],v=o[11],T=o[12],E=o[13],M=o[14],P=o[15];if(r[0].setComponents(h-c,g-p,v-x,P-T).normalize(),r[1].setComponents(h+c,g+p,v+x,P+T).normalize(),r[2].setComponents(h+l,g+d,v+b,P+E).normalize(),r[3].setComponents(h-l,g-d,v-b,P-E).normalize(),n)r[4].setComponents(u,m,y,M).normalize(),r[5].setComponents(h-u,g-m,v-y,P-M).normalize();else if(r[4].setComponents(h-u,g-m,v-y,P-M).normalize(),t===oi)r[5].setComponents(h+u,g+m,v+y,P+M).normalize();else if(t===bo)r[5].setComponents(u,m,y,M).normalize();else throw new Error("THREE.Frustum.setFromProjectionMatrix(): Invalid coordinate system: "+t);return this}intersectsObject(e){if(e.boundingSphere!==void 0)e.boundingSphere===null&&e.computeBoundingSphere(),Br.copy(e.boundingSphere).applyMatrix4(e.matrixWorld);else{let t=e.geometry;t.boundingSphere===null&&t.computeBoundingSphere(),Br.copy(t.boundingSphere).applyMatrix4(e.matrixWorld)}return this.intersectsSphere(Br)}intersectsSprite(e){Br.center.set(0,0,0);let t=fx.distanceTo(e.center);return Br.radius=.7071067811865476+t,Br.applyMatrix4(e.matrixWorld),this.intersectsSphere(Br)}intersectsSphere(e){let t=this.planes,n=e.center,r=-e.radius;for(let o=0;o<6;o++)if(t[o].distanceToPoint(n)<r)return!1;return!0}intersectsBox(e){let t=this.planes;for(let n=0;n<6;n++){let r=t[n];if(tc.x=r.normal.x>0?e.max.x:e.min.x,tc.y=r.normal.y>0?e.max.y:e.min.y,tc.z=r.normal.z>0?e.max.z:e.min.z,r.distanceToPoint(tc)<0)return!1}return!0}containsPoint(e){let t=this.planes;for(let n=0;n<6;n++)if(t[n].distanceToPoint(e)<0)return!1;return!0}clone(){return new this.constructor().copy(this)}};var gc=class extends Di{constructor(e){super(),this.isPointsMaterial=!0,this.type="PointsMaterial",this.color=new Je(16777215),this.map=null,this.alphaMap=null,this.size=1,this.sizeAttenuation=!0,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.alphaMap=e.alphaMap,this.size=e.size,this.sizeAttenuation=e.sizeAttenuation,this.fog=e.fog,this}},Kd=new Dt,tu=new Eo,nc=new Ki,ic=new j,nu=class extends an{constructor(e=new zt,t=new gc){super(),this.isPoints=!0,this.type="Points",this.geometry=e,this.material=t,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.updateMorphTargets()}copy(e,t){return super.copy(e,t),this.material=Array.isArray(e.material)?e.material.slice():e.material,this.geometry=e.geometry,this}raycast(e,t){let n=this.geometry,r=this.matrixWorld,o=e.params.Points.threshold,c=n.drawRange;if(n.boundingSphere===null&&n.computeBoundingSphere(),nc.copy(n.boundingSphere),nc.applyMatrix4(r),nc.radius+=o,e.ray.intersectsSphere(nc)===!1)return;Kd.copy(r).invert(),tu.copy(e.ray).applyMatrix4(Kd);let l=o/((this.scale.x+this.scale.y+this.scale.z)/3),u=l*l,h=n.index,d=n.attributes.position;if(h!==null){let m=Math.max(0,c.start),g=Math.min(h.count,c.start+c.count);for(let x=m,b=g;x<b;x++){let y=h.getX(x);ic.fromBufferAttribute(d,y),Qd(ic,y,u,r,e,t,this)}}else{let m=Math.max(0,c.start),g=Math.min(d.count,c.start+c.count);for(let x=m,b=g;x<b;x++)ic.fromBufferAttribute(d,x),Qd(ic,x,u,r,e,t,this)}}updateMorphTargets(){let t=this.geometry.morphAttributes,n=Object.keys(t);if(n.length>0){let r=t[n[0]];if(r!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let o=0,c=r.length;o<c;o++){let l=r[o].name||String(o);this.morphTargetInfluences.push(0),this.morphTargetDictionary[l]=o}}}}};function Qd(i,e,t,n,r,o,c){let l=tu.distanceSqToPoint(i);if(l<t){let u=new j;tu.closestPointToPoint(i,u),u.applyMatrix4(n);let h=r.ray.origin.distanceTo(u);if(h<r.near||h>r.far)return;o.push({distance:h,distanceToRay:Math.sqrt(l),point:u,index:e,face:null,faceIndex:null,barycoord:null,object:c})}}var Lo=class extends xn{constructor(e,t,n,r,o,c,l,u,h){super(e,t,n,r,o,c,l,u,h),this.isCanvasTexture=!0,this.needsUpdate=!0}},Uo=class extends xn{constructor(e,t,n=Sr,r,o,c,l=Cn,u=Cn,h,p=Is,d=1){if(p!==Is&&p!==Vs)throw new Error("DepthTexture format must be either THREE.DepthFormat or THREE.DepthStencilFormat");let m={width:e,height:t,depth:d};super(m,r,o,c,l,u,p,n,h),this.isDepthTexture=!0,this.flipY=!1,this.generateMipmaps=!1,this.compareFunction=null}copy(e){return super.copy(e),this.source=new Fs(Object.assign({},e.image)),this.compareFunction=e.compareFunction,this}toJSON(e){let t=super.toJSON(e);return this.compareFunction!==null&&(t.compareFunction=this.compareFunction),t}},No=class extends xn{constructor(e=null){super(),this.sourceTexture=e,this.isExternalTexture=!0}copy(e){return super.copy(e),this.sourceTexture=e.sourceTexture,this}};var iu=class i extends zt{constructor(e=1,t=32,n=0,r=Math.PI*2){super(),this.type="CircleGeometry",this.parameters={radius:e,segments:t,thetaStart:n,thetaLength:r},t=Math.max(3,t);let o=[],c=[],l=[],u=[],h=new j,p=new ft;c.push(0,0,0),l.push(0,0,1),u.push(.5,.5);for(let d=0,m=3;d<=t;d++,m+=3){let g=n+d/t*r;h.x=e*Math.cos(g),h.y=e*Math.sin(g),c.push(h.x,h.y,h.z),l.push(0,0,1),p.x=(c[m]/e+1)/2,p.y=(c[m+1]/e+1)/2,u.push(p.x,p.y)}for(let d=1;d<=t;d++)o.push(d,d+1,0);this.setIndex(o),this.setAttribute("position",new lt(c,3)),this.setAttribute("normal",new lt(l,3)),this.setAttribute("uv",new lt(u,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radius,e.segments,e.thetaStart,e.thetaLength)}},Wr=class i extends zt{constructor(e=1,t=1,n=1,r=32,o=1,c=!1,l=0,u=Math.PI*2){super(),this.type="CylinderGeometry",this.parameters={radiusTop:e,radiusBottom:t,height:n,radialSegments:r,heightSegments:o,openEnded:c,thetaStart:l,thetaLength:u};let h=this;r=Math.floor(r),o=Math.floor(o);let p=[],d=[],m=[],g=[],x=0,b=[],y=n/2,v=0;T(),c===!1&&(e>0&&E(!0),t>0&&E(!1)),this.setIndex(p),this.setAttribute("position",new lt(d,3)),this.setAttribute("normal",new lt(m,3)),this.setAttribute("uv",new lt(g,2));function T(){let M=new j,P=new j,C=0,O=(t-e)/n;for(let F=0;F<=o;F++){let R=[],A=F/o,B=A*(t-e)+e;for(let N=0;N<=r;N++){let G=N/r,X=G*u+l,Y=Math.sin(X),q=Math.cos(X);P.x=B*Y,P.y=-A*n+y,P.z=B*q,d.push(P.x,P.y,P.z),M.set(Y,O,q).normalize(),m.push(M.x,M.y,M.z),g.push(G,1-A),R.push(x++)}b.push(R)}for(let F=0;F<r;F++)for(let R=0;R<o;R++){let A=b[R][F],B=b[R+1][F],N=b[R+1][F+1],G=b[R][F+1];(e>0||R!==0)&&(p.push(A,B,G),C+=3),(t>0||R!==o-1)&&(p.push(B,N,G),C+=3)}h.addGroup(v,C,0),v+=C}function E(M){let P=x,C=new ft,O=new j,F=0,R=M===!0?e:t,A=M===!0?1:-1;for(let N=1;N<=r;N++)d.push(0,y*A,0),m.push(0,A,0),g.push(.5,.5),x++;let B=x;for(let N=0;N<=r;N++){let X=N/r*u+l,Y=Math.cos(X),q=Math.sin(X);O.x=R*q,O.y=y*A,O.z=R*Y,d.push(O.x,O.y,O.z),m.push(0,A,0),C.x=Y*.5+.5,C.y=q*.5*A+.5,g.push(C.x,C.y),x++}for(let N=0;N<r;N++){let G=P+N,X=B+N;M===!0?p.push(X,X+1,G):p.push(X+1,X,G),F+=3}h.addGroup(v,F,M===!0?1:2),v+=F}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radiusTop,e.radiusBottom,e.height,e.radialSegments,e.heightSegments,e.openEnded,e.thetaStart,e.thetaLength)}},Oo=class i extends Wr{constructor(e=1,t=1,n=32,r=1,o=!1,c=0,l=Math.PI*2){super(0,e,t,n,r,o,c,l),this.type="ConeGeometry",this.parameters={radius:e,height:t,radialSegments:n,heightSegments:r,openEnded:o,thetaStart:c,thetaLength:l}}static fromJSON(e){return new i(e.radius,e.height,e.radialSegments,e.heightSegments,e.openEnded,e.thetaStart,e.thetaLength)}},ko=class i extends zt{constructor(e=[],t=[],n=1,r=0){super(),this.type="PolyhedronGeometry",this.parameters={vertices:e,indices:t,radius:n,detail:r};let o=[],c=[];l(r),h(n),p(),this.setAttribute("position",new lt(o,3)),this.setAttribute("normal",new lt(o.slice(),3)),this.setAttribute("uv",new lt(c,2)),r===0?this.computeVertexNormals():this.normalizeNormals();function l(T){let E=new j,M=new j,P=new j;for(let C=0;C<t.length;C+=3)g(t[C+0],E),g(t[C+1],M),g(t[C+2],P),u(E,M,P,T)}function u(T,E,M,P){let C=P+1,O=[];for(let F=0;F<=C;F++){O[F]=[];let R=T.clone().lerp(M,F/C),A=E.clone().lerp(M,F/C),B=C-F;for(let N=0;N<=B;N++)N===0&&F===C?O[F][N]=R:O[F][N]=R.clone().lerp(A,N/B)}for(let F=0;F<C;F++)for(let R=0;R<2*(C-F)-1;R++){let A=Math.floor(R/2);R%2===0?(m(O[F][A+1]),m(O[F+1][A]),m(O[F][A])):(m(O[F][A+1]),m(O[F+1][A+1]),m(O[F+1][A]))}}function h(T){let E=new j;for(let M=0;M<o.length;M+=3)E.x=o[M+0],E.y=o[M+1],E.z=o[M+2],E.normalize().multiplyScalar(T),o[M+0]=E.x,o[M+1]=E.y,o[M+2]=E.z}function p(){let T=new j;for(let E=0;E<o.length;E+=3){T.x=o[E+0],T.y=o[E+1],T.z=o[E+2];let M=y(T)/2/Math.PI+.5,P=v(T)/Math.PI+.5;c.push(M,1-P)}x(),d()}function d(){for(let T=0;T<c.length;T+=6){let E=c[T+0],M=c[T+2],P=c[T+4],C=Math.max(E,M,P),O=Math.min(E,M,P);C>.9&&O<.1&&(E<.2&&(c[T+0]+=1),M<.2&&(c[T+2]+=1),P<.2&&(c[T+4]+=1))}}function m(T){o.push(T.x,T.y,T.z)}function g(T,E){let M=T*3;E.x=e[M+0],E.y=e[M+1],E.z=e[M+2]}function x(){let T=new j,E=new j,M=new j,P=new j,C=new ft,O=new ft,F=new ft;for(let R=0,A=0;R<o.length;R+=9,A+=6){T.set(o[R+0],o[R+1],o[R+2]),E.set(o[R+3],o[R+4],o[R+5]),M.set(o[R+6],o[R+7],o[R+8]),C.set(c[A+0],c[A+1]),O.set(c[A+2],c[A+3]),F.set(c[A+4],c[A+5]),P.copy(T).add(E).add(M).divideScalar(3);let B=y(P);b(C,A+0,T,B),b(O,A+2,E,B),b(F,A+4,M,B)}}function b(T,E,M,P){P<0&&T.x===1&&(c[E]=T.x-1),M.x===0&&M.z===0&&(c[E]=P/2/Math.PI+.5)}function y(T){return Math.atan2(T.z,-T.x)}function v(T){return Math.atan2(-T.y,Math.sqrt(T.x*T.x+T.z*T.z))}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.vertices,e.indices,e.radius,e.details)}},Bo=class i extends ko{constructor(e=1,t=0){let n=(1+Math.sqrt(5))/2,r=1/n,o=[-1,-1,-1,-1,-1,1,-1,1,-1,-1,1,1,1,-1,-1,1,-1,1,1,1,-1,1,1,1,0,-r,-n,0,-r,n,0,r,-n,0,r,n,-r,-n,0,-r,n,0,r,-n,0,r,n,0,-n,0,-r,n,0,-r,-n,0,r,n,0,r],c=[3,11,7,3,7,15,3,15,13,7,19,17,7,17,6,7,6,15,17,4,8,17,8,10,17,10,6,8,0,16,8,16,2,8,2,10,0,12,1,0,1,18,0,18,16,6,10,2,6,2,13,6,13,15,2,16,18,2,18,3,2,3,13,18,1,9,18,9,11,18,11,3,4,14,12,4,12,0,4,0,8,11,9,5,11,5,19,11,19,7,19,5,14,19,14,4,19,4,17,1,12,14,1,14,5,1,5,9];super(o,c,e,t),this.type="DodecahedronGeometry",this.parameters={radius:e,detail:t}}static fromJSON(e){return new i(e.radius,e.detail)}};var zo=class i extends ko{constructor(e=1,t=0){let n=(1+Math.sqrt(5))/2,r=[-1,n,0,1,n,0,-1,-n,0,1,-n,0,0,-1,n,0,1,n,0,-1,-n,0,1,-n,n,0,-1,n,0,1,-n,0,-1,-n,0,1],o=[0,11,5,0,5,1,0,1,7,0,7,10,0,10,11,1,5,9,5,11,4,11,10,2,10,7,6,7,1,8,3,9,4,3,4,2,3,2,6,3,6,8,3,8,9,4,9,5,2,4,11,6,2,10,8,6,7,9,8,1];super(r,o,e,t),this.type="IcosahedronGeometry",this.parameters={radius:e,detail:t}}static fromJSON(e){return new i(e.radius,e.detail)}};var vr=class i extends zt{constructor(e=1,t=1,n=1,r=1){super(),this.type="PlaneGeometry",this.parameters={width:e,height:t,widthSegments:n,heightSegments:r};let o=e/2,c=t/2,l=Math.floor(n),u=Math.floor(r),h=l+1,p=u+1,d=e/l,m=t/u,g=[],x=[],b=[],y=[];for(let v=0;v<p;v++){let T=v*m-c;for(let E=0;E<h;E++){let M=E*d-o;x.push(M,-T,0),b.push(0,0,1),y.push(E/l),y.push(1-v/u)}}for(let v=0;v<u;v++)for(let T=0;T<l;T++){let E=T+h*v,M=T+h*(v+1),P=T+1+h*(v+1),C=T+1+h*v;g.push(E,M,C),g.push(M,P,C)}this.setIndex(g),this.setAttribute("position",new lt(x,3)),this.setAttribute("normal",new lt(b,3)),this.setAttribute("uv",new lt(y,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.width,e.height,e.widthSegments,e.heightSegments)}},ru=class i extends zt{constructor(e=.5,t=1,n=32,r=1,o=0,c=Math.PI*2){super(),this.type="RingGeometry",this.parameters={innerRadius:e,outerRadius:t,thetaSegments:n,phiSegments:r,thetaStart:o,thetaLength:c},n=Math.max(3,n),r=Math.max(1,r);let l=[],u=[],h=[],p=[],d=e,m=(t-e)/r,g=new j,x=new ft;for(let b=0;b<=r;b++){for(let y=0;y<=n;y++){let v=o+y/n*c;g.x=d*Math.cos(v),g.y=d*Math.sin(v),u.push(g.x,g.y,g.z),h.push(0,0,1),x.x=(g.x/t+1)/2,x.y=(g.y/t+1)/2,p.push(x.x,x.y)}d+=m}for(let b=0;b<r;b++){let y=b*(n+1);for(let v=0;v<n;v++){let T=v+y,E=T,M=T+n+1,P=T+n+2,C=T+1;l.push(E,M,C),l.push(M,P,C)}}this.setIndex(l),this.setAttribute("position",new lt(u,3)),this.setAttribute("normal",new lt(h,3)),this.setAttribute("uv",new lt(p,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.innerRadius,e.outerRadius,e.thetaSegments,e.phiSegments,e.thetaStart,e.thetaLength)}};var Vo=class i extends zt{constructor(e=1,t=32,n=16,r=0,o=Math.PI*2,c=0,l=Math.PI){super(),this.type="SphereGeometry",this.parameters={radius:e,widthSegments:t,heightSegments:n,phiStart:r,phiLength:o,thetaStart:c,thetaLength:l},t=Math.max(3,Math.floor(t)),n=Math.max(2,Math.floor(n));let u=Math.min(c+l,Math.PI),h=0,p=[],d=new j,m=new j,g=[],x=[],b=[],y=[];for(let v=0;v<=n;v++){let T=[],E=v/n,M=0;v===0&&c===0?M=.5/t:v===n&&u===Math.PI&&(M=-.5/t);for(let P=0;P<=t;P++){let C=P/t;d.x=-e*Math.cos(r+C*o)*Math.sin(c+E*l),d.y=e*Math.cos(c+E*l),d.z=e*Math.sin(r+C*o)*Math.sin(c+E*l),x.push(d.x,d.y,d.z),m.copy(d).normalize(),b.push(m.x,m.y,m.z),y.push(C+M,1-E),T.push(h++)}p.push(T)}for(let v=0;v<n;v++)for(let T=0;T<t;T++){let E=p[v][T+1],M=p[v][T],P=p[v+1][T],C=p[v+1][T+1];(v!==0||c>0)&&g.push(E,M,C),(v!==n-1||u<Math.PI)&&g.push(M,P,C)}this.setIndex(g),this.setAttribute("position",new lt(x,3)),this.setAttribute("normal",new lt(b,3)),this.setAttribute("uv",new lt(y,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radius,e.widthSegments,e.heightSegments,e.phiStart,e.phiLength,e.thetaStart,e.thetaLength)}};var su=class i extends zt{constructor(e=1,t=.4,n=12,r=48,o=Math.PI*2){super(),this.type="TorusGeometry",this.parameters={radius:e,tube:t,radialSegments:n,tubularSegments:r,arc:o},n=Math.floor(n),r=Math.floor(r);let c=[],l=[],u=[],h=[],p=new j,d=new j,m=new j;for(let g=0;g<=n;g++)for(let x=0;x<=r;x++){let b=x/r*o,y=g/n*Math.PI*2;d.x=(e+t*Math.cos(y))*Math.cos(b),d.y=(e+t*Math.cos(y))*Math.sin(b),d.z=t*Math.sin(y),l.push(d.x,d.y,d.z),p.x=e*Math.cos(b),p.y=e*Math.sin(b),m.subVectors(d,p).normalize(),u.push(m.x,m.y,m.z),h.push(x/r),h.push(g/n)}for(let g=1;g<=n;g++)for(let x=1;x<=r;x++){let b=(r+1)*g+x-1,y=(r+1)*(g-1)+x-1,v=(r+1)*(g-1)+x,T=(r+1)*g+x;c.push(b,y,T),c.push(y,v,T)}this.setIndex(c),this.setAttribute("position",new lt(l,3)),this.setAttribute("normal",new lt(u,3)),this.setAttribute("uv",new lt(h,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new i(e.radius,e.tube,e.radialSegments,e.tubularSegments,e.arc)}};var ou=class extends Di{constructor(e){super(),this.isMeshStandardMaterial=!0,this.type="MeshStandardMaterial",this.defines={STANDARD:""},this.color=new Je(16777215),this.roughness=1,this.metalness=0,this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new Je(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=bl,this.normalScale=new ft(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.roughnessMap=null,this.metalnessMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Sn,this.envMapIntensity=1,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.defines={STANDARD:""},this.color.copy(e.color),this.roughness=e.roughness,this.metalness=e.metalness,this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.emissive.copy(e.emissive),this.emissiveMap=e.emissiveMap,this.emissiveIntensity=e.emissiveIntensity,this.bumpMap=e.bumpMap,this.bumpScale=e.bumpScale,this.normalMap=e.normalMap,this.normalMapType=e.normalMapType,this.normalScale.copy(e.normalScale),this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.roughnessMap=e.roughnessMap,this.metalnessMap=e.metalnessMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.envMapIntensity=e.envMapIntensity,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.flatShading=e.flatShading,this.fog=e.fog,this}};var ui=class extends Di{constructor(e){super(),this.isMeshLambertMaterial=!0,this.type="MeshLambertMaterial",this.color=new Je(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new Je(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=bl,this.normalScale=new ft(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Sn,this.combine=Oc,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.emissive.copy(e.emissive),this.emissiveMap=e.emissiveMap,this.emissiveIntensity=e.emissiveIntensity,this.bumpMap=e.bumpMap,this.bumpScale=e.bumpScale,this.normalMap=e.normalMap,this.normalMapType=e.normalMapType,this.normalScale.copy(e.normalScale),this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.specularMap=e.specularMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.combine=e.combine,this.reflectivity=e.reflectivity,this.refractionRatio=e.refractionRatio,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.flatShading=e.flatShading,this.fog=e.fog,this}},_c=class extends Di{constructor(e){super(),this.isMeshDepthMaterial=!0,this.type="MeshDepthMaterial",this.depthPacking=Lp,this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.wireframe=!1,this.wireframeLinewidth=1,this.setValues(e)}copy(e){return super.copy(e),this.depthPacking=e.depthPacking,this.map=e.map,this.alphaMap=e.alphaMap,this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this}},vc=class extends Di{constructor(e){super(),this.isMeshDistanceMaterial=!0,this.type="MeshDistanceMaterial",this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.setValues(e)}copy(e){return super.copy(e),this.map=e.map,this.alphaMap=e.alphaMap,this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this}};function rc(i,e){return!i||i.constructor===e?i:typeof e.BYTES_PER_ELEMENT=="number"?new e(i):Array.prototype.slice.call(i)}function dx(i){return ArrayBuffer.isView(i)&&!(i instanceof DataView)}var Xr=class{constructor(e,t,n,r){this.parameterPositions=e,this._cachedIndex=0,this.resultBuffer=r!==void 0?r:new t.constructor(n),this.sampleValues=t,this.valueSize=n,this.settings=null,this.DefaultSettings_={}}evaluate(e){let t=this.parameterPositions,n=this._cachedIndex,r=t[n],o=t[n-1];e:{t:{let c;n:{i:if(!(e<r)){for(let l=n+2;;){if(r===void 0){if(e<o)break i;return n=t.length,this._cachedIndex=n,this.copySampleValue_(n-1)}if(n===l)break;if(o=r,r=t[++n],e<r)break t}c=t.length;break n}if(!(e>=o)){let l=t[1];e<l&&(n=2,o=l);for(let u=n-2;;){if(o===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(n===u)break;if(r=o,o=t[--n-1],e>=o)break t}c=n,n=0;break n}break e}for(;n<c;){let l=n+c>>>1;e<t[l]?c=l:n=l+1}if(r=t[n],o=t[n-1],o===void 0)return this._cachedIndex=0,this.copySampleValue_(0);if(r===void 0)return n=t.length,this._cachedIndex=n,this.copySampleValue_(n-1)}this._cachedIndex=n,this.intervalChanged_(n,o,r)}return this.interpolate_(n,o,e,r)}getSettings_(){return this.settings||this.DefaultSettings_}copySampleValue_(e){let t=this.resultBuffer,n=this.sampleValues,r=this.valueSize,o=e*r;for(let c=0;c!==r;++c)t[c]=n[o+c];return t}interpolate_(){throw new Error("call to abstract method")}intervalChanged_(){}},yc=class extends Xr{constructor(e,t,n,r){super(e,t,n,r),this._weightPrev=-0,this._offsetPrev=-0,this._weightNext=-0,this._offsetNext=-0,this.DefaultSettings_={endingStart:Zh,endingEnd:Zh}}intervalChanged_(e,t,n){let r=this.parameterPositions,o=e-2,c=e+1,l=r[o],u=r[c];if(l===void 0)switch(this.getSettings_().endingStart){case Jh:o=e,l=2*t-n;break;case jh:o=r.length-2,l=t+r[o]-r[o+1];break;default:o=e,l=n}if(u===void 0)switch(this.getSettings_().endingEnd){case Jh:c=e,u=2*n-t;break;case jh:c=1,u=n+r[1]-r[0];break;default:c=e-1,u=t}let h=(n-t)*.5,p=this.valueSize;this._weightPrev=h/(t-l),this._weightNext=h/(u-n),this._offsetPrev=o*p,this._offsetNext=c*p}interpolate_(e,t,n,r){let o=this.resultBuffer,c=this.sampleValues,l=this.valueSize,u=e*l,h=u-l,p=this._offsetPrev,d=this._offsetNext,m=this._weightPrev,g=this._weightNext,x=(n-t)/(r-t),b=x*x,y=b*x,v=-m*y+2*m*b-m*x,T=(1+m)*y+(-1.5-2*m)*b+(-.5+m)*x+1,E=(-1-g)*y+(1.5+g)*b+.5*x,M=g*y-g*b;for(let P=0;P!==l;++P)o[P]=v*c[p+P]+T*c[h+P]+E*c[u+P]+M*c[d+P];return o}},xc=class extends Xr{constructor(e,t,n,r){super(e,t,n,r)}interpolate_(e,t,n,r){let o=this.resultBuffer,c=this.sampleValues,l=this.valueSize,u=e*l,h=u-l,p=(n-t)/(r-t),d=1-p;for(let m=0;m!==l;++m)o[m]=c[h+m]*d+c[u+m]*p;return o}},Sc=class extends Xr{constructor(e,t,n,r){super(e,t,n,r)}interpolate_(e){return this.copySampleValue_(e-1)}},zn=class{constructor(e,t,n,r){if(e===void 0)throw new Error("THREE.KeyframeTrack: track name is undefined");if(t===void 0||t.length===0)throw new Error("THREE.KeyframeTrack: no keyframes in track named "+e);this.name=e,this.times=rc(t,this.TimeBufferType),this.values=rc(n,this.ValueBufferType),this.setInterpolation(r||this.DefaultInterpolation)}static toJSON(e){let t=e.constructor,n;if(t.toJSON!==this.toJSON)n=t.toJSON(e);else{n={name:e.name,times:rc(e.times,Array),values:rc(e.values,Array)};let r=e.getInterpolation();r!==e.DefaultInterpolation&&(n.interpolation=r)}return n.type=e.ValueTypeName,n}InterpolantFactoryMethodDiscrete(e){return new Sc(this.times,this.values,this.getValueSize(),e)}InterpolantFactoryMethodLinear(e){return new xc(this.times,this.values,this.getValueSize(),e)}InterpolantFactoryMethodSmooth(e){return new yc(this.times,this.values,this.getValueSize(),e)}setInterpolation(e){let t;switch(e){case xo:t=this.InterpolantFactoryMethodDiscrete;break;case lc:t=this.InterpolantFactoryMethodLinear;break;case sc:t=this.InterpolantFactoryMethodSmooth;break}if(t===void 0){let n="unsupported interpolation for "+this.ValueTypeName+" keyframe track named "+this.name;if(this.createInterpolant===void 0)if(e!==this.DefaultInterpolation)this.setInterpolation(this.DefaultInterpolation);else throw new Error(n);return console.warn("THREE.KeyframeTrack:",n),this}return this.createInterpolant=t,this}getInterpolation(){switch(this.createInterpolant){case this.InterpolantFactoryMethodDiscrete:return xo;case this.InterpolantFactoryMethodLinear:return lc;case this.InterpolantFactoryMethodSmooth:return sc}}getValueSize(){return this.values.length/this.times.length}shift(e){if(e!==0){let t=this.times;for(let n=0,r=t.length;n!==r;++n)t[n]+=e}return this}scale(e){if(e!==1){let t=this.times;for(let n=0,r=t.length;n!==r;++n)t[n]*=e}return this}trim(e,t){let n=this.times,r=n.length,o=0,c=r-1;for(;o!==r&&n[o]<e;)++o;for(;c!==-1&&n[c]>t;)--c;if(++c,o!==0||c!==r){o>=c&&(c=Math.max(c,1),o=c-1);let l=this.getValueSize();this.times=n.slice(o,c),this.values=this.values.slice(o*l,c*l)}return this}validate(){let e=!0,t=this.getValueSize();t-Math.floor(t)!==0&&(console.error("THREE.KeyframeTrack: Invalid value size in track.",this),e=!1);let n=this.times,r=this.values,o=n.length;o===0&&(console.error("THREE.KeyframeTrack: Track is empty.",this),e=!1);let c=null;for(let l=0;l!==o;l++){let u=n[l];if(typeof u=="number"&&isNaN(u)){console.error("THREE.KeyframeTrack: Time is not a valid number.",this,l,u),e=!1;break}if(c!==null&&c>u){console.error("THREE.KeyframeTrack: Out of order keys.",this,l,u,c),e=!1;break}c=u}if(r!==void 0&&dx(r))for(let l=0,u=r.length;l!==u;++l){let h=r[l];if(isNaN(h)){console.error("THREE.KeyframeTrack: Value is not a valid number.",this,l,h),e=!1;break}}return e}optimize(){let e=this.times.slice(),t=this.values.slice(),n=this.getValueSize(),r=this.getInterpolation()===sc,o=e.length-1,c=1;for(let l=1;l<o;++l){let u=!1,h=e[l],p=e[l+1];if(h!==p&&(l!==1||h!==e[0]))if(r)u=!0;else{let d=l*n,m=d-n,g=d+n;for(let x=0;x!==n;++x){let b=t[d+x];if(b!==t[m+x]||b!==t[g+x]){u=!0;break}}}if(u){if(l!==c){e[c]=e[l];let d=l*n,m=c*n;for(let g=0;g!==n;++g)t[m+g]=t[d+g]}++c}}if(o>0){e[c]=e[o];for(let l=o*n,u=c*n,h=0;h!==n;++h)t[u+h]=t[l+h];++c}return c!==e.length?(this.times=e.slice(0,c),this.values=t.slice(0,c*n)):(this.times=e,this.values=t),this}clone(){let e=this.times.slice(),t=this.values.slice(),n=this.constructor,r=new n(this.name,e,t);return r.createInterpolant=this.createInterpolant,r}};zn.prototype.ValueTypeName="";zn.prototype.TimeBufferType=Float32Array;zn.prototype.ValueBufferType=Float32Array;zn.prototype.DefaultInterpolation=lc;var yr=class extends zn{constructor(e,t,n){super(e,t,n)}};yr.prototype.ValueTypeName="bool";yr.prototype.ValueBufferType=Array;yr.prototype.DefaultInterpolation=xo;yr.prototype.InterpolantFactoryMethodLinear=void 0;yr.prototype.InterpolantFactoryMethodSmooth=void 0;var bc=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}};bc.prototype.ValueTypeName="color";var Mc=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}};Mc.prototype.ValueTypeName="number";var wc=class extends Xr{constructor(e,t,n,r){super(e,t,n,r)}interpolate_(e,t,n,r){let o=this.resultBuffer,c=this.sampleValues,l=this.valueSize,u=(n-t)/(r-t),h=e*l;for(let p=h+l;h!==p;h+=4)Jn.slerpFlat(o,0,c,h-l,c,h,u);return o}},Ho=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}InterpolantFactoryMethodLinear(e){return new wc(this.times,this.values,this.getValueSize(),e)}};Ho.prototype.ValueTypeName="quaternion";Ho.prototype.InterpolantFactoryMethodSmooth=void 0;var xr=class extends zn{constructor(e,t,n){super(e,t,n)}};xr.prototype.ValueTypeName="string";xr.prototype.ValueBufferType=Array;xr.prototype.DefaultInterpolation=xo;xr.prototype.InterpolantFactoryMethodLinear=void 0;xr.prototype.InterpolantFactoryMethodSmooth=void 0;var Ec=class extends zn{constructor(e,t,n,r){super(e,t,n,r)}};Ec.prototype.ValueTypeName="vector";var Tc=class{constructor(e,t,n){let r=this,o=!1,c=0,l=0,u,h=[];this.onStart=void 0,this.onLoad=e,this.onProgress=t,this.onError=n,this.abortController=new AbortController,this.itemStart=function(p){l++,o===!1&&r.onStart!==void 0&&r.onStart(p,c,l),o=!0},this.itemEnd=function(p){c++,r.onProgress!==void 0&&r.onProgress(p,c,l),c===l&&(o=!1,r.onLoad!==void 0&&r.onLoad())},this.itemError=function(p){r.onError!==void 0&&r.onError(p)},this.resolveURL=function(p){return u?u(p):p},this.setURLModifier=function(p){return u=p,this},this.addHandler=function(p,d){return h.push(p,d),this},this.removeHandler=function(p){let d=h.indexOf(p);return d!==-1&&h.splice(d,2),this},this.getHandler=function(p){for(let d=0,m=h.length;d<m;d+=2){let g=h[d],x=h[d+1];if(g.global&&(g.lastIndex=0),g.test(p))return x}return null},this.abort=function(){return this.abortController.abort(),this.abortController=new AbortController,this}}},Yp=new Tc,Ac=class{constructor(e){this.manager=e!==void 0?e:Yp,this.crossOrigin="anonymous",this.withCredentials=!1,this.path="",this.resourcePath="",this.requestHeader={}}load(){}loadAsync(e,t){let n=this;return new Promise(function(r,o){n.load(e,r,t,o)})}parse(){}setCrossOrigin(e){return this.crossOrigin=e,this}setWithCredentials(e){return this.withCredentials=e,this}setPath(e){return this.path=e,this}setResourcePath(e){return this.resourcePath=e,this}setRequestHeader(e){return this.requestHeader=e,this}abort(){return this}};Ac.DEFAULT_MATERIAL_NAME="__DEFAULT";var Os=class extends an{constructor(e,t=1){super(),this.isLight=!0,this.type="Light",this.color=new Je(e),this.intensity=t}dispose(){}copy(e,t){return super.copy(e,t),this.color.copy(e.color),this.intensity=e.intensity,this}toJSON(e){let t=super.toJSON(e);return t.object.color=this.color.getHex(),t.object.intensity=this.intensity,this.groundColor!==void 0&&(t.object.groundColor=this.groundColor.getHex()),this.distance!==void 0&&(t.object.distance=this.distance),this.angle!==void 0&&(t.object.angle=this.angle),this.decay!==void 0&&(t.object.decay=this.decay),this.penumbra!==void 0&&(t.object.penumbra=this.penumbra),this.shadow!==void 0&&(t.object.shadow=this.shadow.toJSON()),this.target!==void 0&&(t.object.target=this.target.uuid),t}},Go=class extends Os{constructor(e,t,n){super(e,n),this.isHemisphereLight=!0,this.type="HemisphereLight",this.position.copy(an.DEFAULT_UP),this.updateMatrix(),this.groundColor=new Je(t)}copy(e,t){return super.copy(e,t),this.groundColor.copy(e.groundColor),this}},$h=new Dt,ep=new j,tp=new j,Cc=class{constructor(e){this.camera=e,this.intensity=1,this.bias=0,this.normalBias=0,this.radius=1,this.blurSamples=8,this.mapSize=new ft(512,512),this.mapType=fi,this.map=null,this.mapPass=null,this.matrix=new Dt,this.autoUpdate=!0,this.needsUpdate=!1,this._frustum=new Ns,this._frameExtents=new ft(1,1),this._viewportCount=1,this._viewports=[new Rt(0,0,1,1)]}getViewportCount(){return this._viewportCount}getFrustum(){return this._frustum}updateMatrices(e){let t=this.camera,n=this.matrix;ep.setFromMatrixPosition(e.matrixWorld),t.position.copy(ep),tp.setFromMatrixPosition(e.target.matrixWorld),t.lookAt(tp),t.updateMatrixWorld(),$h.multiplyMatrices(t.projectionMatrix,t.matrixWorldInverse),this._frustum.setFromProjectionMatrix($h,t.coordinateSystem,t.reversedDepth),t.reversedDepth?n.set(.5,0,0,.5,0,.5,0,.5,0,0,1,0,0,0,0,1):n.set(.5,0,0,.5,0,.5,0,.5,0,0,.5,.5,0,0,0,1),n.multiply($h)}getViewport(e){return this._viewports[e]}getFrameExtents(){return this._frameExtents}dispose(){this.map&&this.map.dispose(),this.mapPass&&this.mapPass.dispose()}copy(e){return this.camera=e.camera.clone(),this.intensity=e.intensity,this.bias=e.bias,this.radius=e.radius,this.autoUpdate=e.autoUpdate,this.needsUpdate=e.needsUpdate,this.normalBias=e.normalBias,this.blurSamples=e.blurSamples,this.mapSize.copy(e.mapSize),this}clone(){return new this.constructor().copy(this)}toJSON(){let e={};return this.intensity!==1&&(e.intensity=this.intensity),this.bias!==0&&(e.bias=this.bias),this.normalBias!==0&&(e.normalBias=this.normalBias),this.radius!==1&&(e.radius=this.radius),(this.mapSize.x!==512||this.mapSize.y!==512)&&(e.mapSize=this.mapSize.toArray()),e.camera=this.camera.toJSON(!1).object,delete e.camera.matrix,e}};var np=new Dt,yo=new j,Yh=new j,au=class extends Cc{constructor(){super(new yn(90,1,.5,500)),this.isPointLightShadow=!0,this._frameExtents=new ft(4,2),this._viewportCount=6,this._viewports=[new Rt(2,1,1,1),new Rt(0,1,1,1),new Rt(3,1,1,1),new Rt(1,1,1,1),new Rt(3,0,1,1),new Rt(1,0,1,1)],this._cubeDirections=[new j(1,0,0),new j(-1,0,0),new j(0,0,1),new j(0,0,-1),new j(0,1,0),new j(0,-1,0)],this._cubeUps=[new j(0,1,0),new j(0,1,0),new j(0,1,0),new j(0,1,0),new j(0,0,1),new j(0,0,-1)]}updateMatrices(e,t=0){let n=this.camera,r=this.matrix,o=e.distance||n.far;o!==n.far&&(n.far=o,n.updateProjectionMatrix()),yo.setFromMatrixPosition(e.matrixWorld),n.position.copy(yo),Yh.copy(n.position),Yh.add(this._cubeDirections[t]),n.up.copy(this._cubeUps[t]),n.lookAt(Yh),n.updateMatrixWorld(),r.makeTranslation(-yo.x,-yo.y,-yo.z),np.multiplyMatrices(n.projectionMatrix,n.matrixWorldInverse),this._frustum.setFromProjectionMatrix(np,n.coordinateSystem,n.reversedDepth)}},cu=class extends Os{constructor(e,t,n=0,r=2){super(e,t),this.isPointLight=!0,this.type="PointLight",this.distance=n,this.decay=r,this.shadow=new au}get power(){return this.intensity*4*Math.PI}set power(e){this.intensity=e/(4*Math.PI)}dispose(){this.shadow.dispose()}copy(e,t){return super.copy(e,t),this.distance=e.distance,this.decay=e.decay,this.shadow=e.shadow.clone(),this}},Wo=class extends Ro{constructor(e=-1,t=1,n=1,r=-1,o=.1,c=2e3){super(),this.isOrthographicCamera=!0,this.type="OrthographicCamera",this.zoom=1,this.view=null,this.left=e,this.right=t,this.top=n,this.bottom=r,this.near=o,this.far=c,this.updateProjectionMatrix()}copy(e,t){return super.copy(e,t),this.left=e.left,this.right=e.right,this.top=e.top,this.bottom=e.bottom,this.near=e.near,this.far=e.far,this.zoom=e.zoom,this.view=e.view===null?null:Object.assign({},e.view),this}setViewOffset(e,t,n,r,o,c){this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=e,this.view.fullHeight=t,this.view.offsetX=n,this.view.offsetY=r,this.view.width=o,this.view.height=c,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){let e=(this.right-this.left)/(2*this.zoom),t=(this.top-this.bottom)/(2*this.zoom),n=(this.right+this.left)/2,r=(this.top+this.bottom)/2,o=n-e,c=n+e,l=r+t,u=r-t;if(this.view!==null&&this.view.enabled){let h=(this.right-this.left)/this.view.fullWidth/this.zoom,p=(this.top-this.bottom)/this.view.fullHeight/this.zoom;o+=h*this.view.offsetX,c=o+h*this.view.width,l-=p*this.view.offsetY,u=l-p*this.view.height}this.projectionMatrix.makeOrthographic(o,c,l,u,this.near,this.far,this.coordinateSystem,this.reversedDepth),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(e){let t=super.toJSON(e);return t.object.zoom=this.zoom,t.object.left=this.left,t.object.right=this.right,t.object.top=this.top,t.object.bottom=this.bottom,t.object.near=this.near,t.object.far=this.far,this.view!==null&&(t.object.view=Object.assign({},this.view)),t}},lu=class extends Cc{constructor(){super(new Wo(-5,5,5,-5,.5,500)),this.isDirectionalLightShadow=!0}},Xo=class extends Os{constructor(e,t){super(e,t),this.isDirectionalLight=!0,this.type="DirectionalLight",this.position.copy(an.DEFAULT_UP),this.updateMatrix(),this.target=new an,this.shadow=new lu}dispose(){this.shadow.dispose()}copy(e){return super.copy(e),this.target=e.target.clone(),this.shadow=e.shadow.clone(),this}};var Rc=class extends yn{constructor(e=[]){super(),this.isArrayCamera=!0,this.isMultiViewCamera=!1,this.cameras=e}};var Cu="\\[\\]\\.:\\/",px=new RegExp("["+Cu+"]","g"),Ru="[^"+Cu+"]",mx="[^"+Cu.replace("\\.","")+"]",gx=/((?:WC+[\/:])*)/.source.replace("WC",Ru),_x=/(WCOD+)?/.source.replace("WCOD",mx),vx=/(?:\.(WC+)(?:\[(.+)\])?)?/.source.replace("WC",Ru),yx=/\.(WC+)(?:\[(.+)\])?/.source.replace("WC",Ru),xx=new RegExp("^"+gx+_x+vx+yx+"$"),Sx=["material","materials","bones","map"],hu=class{constructor(e,t,n){let r=n||Ot.parseTrackName(t);this._targetGroup=e,this._bindings=e.subscribe_(t,r)}getValue(e,t){this.bind();let n=this._targetGroup.nCachedObjects_,r=this._bindings[n];r!==void 0&&r.getValue(e,t)}setValue(e,t){let n=this._bindings;for(let r=this._targetGroup.nCachedObjects_,o=n.length;r!==o;++r)n[r].setValue(e,t)}bind(){let e=this._bindings;for(let t=this._targetGroup.nCachedObjects_,n=e.length;t!==n;++t)e[t].bind()}unbind(){let e=this._bindings;for(let t=this._targetGroup.nCachedObjects_,n=e.length;t!==n;++t)e[t].unbind()}},Ot=class i{constructor(e,t,n){this.path=t,this.parsedPath=n||i.parseTrackName(t),this.node=i.findNode(e,this.parsedPath.nodeName),this.rootNode=e,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}static create(e,t,n){return e&&e.isAnimationObjectGroup?new i.Composite(e,t,n):new i(e,t,n)}static sanitizeNodeName(e){return e.replace(/\s/g,"_").replace(px,"")}static parseTrackName(e){let t=xx.exec(e);if(t===null)throw new Error("PropertyBinding: Cannot parse trackName: "+e);let n={nodeName:t[2],objectName:t[3],objectIndex:t[4],propertyName:t[5],propertyIndex:t[6]},r=n.nodeName&&n.nodeName.lastIndexOf(".");if(r!==void 0&&r!==-1){let o=n.nodeName.substring(r+1);Sx.indexOf(o)!==-1&&(n.nodeName=n.nodeName.substring(0,r),n.objectName=o)}if(n.propertyName===null||n.propertyName.length===0)throw new Error("PropertyBinding: can not parse propertyName from trackName: "+e);return n}static findNode(e,t){if(t===void 0||t===""||t==="."||t===-1||t===e.name||t===e.uuid)return e;if(e.skeleton){let n=e.skeleton.getBoneByName(t);if(n!==void 0)return n}if(e.children){let n=function(o){for(let c=0;c<o.length;c++){let l=o[c];if(l.name===t||l.uuid===t)return l;let u=n(l.children);if(u)return u}return null},r=n(e.children);if(r)return r}return null}_getValue_unavailable(){}_setValue_unavailable(){}_getValue_direct(e,t){e[t]=this.targetObject[this.propertyName]}_getValue_array(e,t){let n=this.resolvedProperty;for(let r=0,o=n.length;r!==o;++r)e[t++]=n[r]}_getValue_arrayElement(e,t){e[t]=this.resolvedProperty[this.propertyIndex]}_getValue_toArray(e,t){this.resolvedProperty.toArray(e,t)}_setValue_direct(e,t){this.targetObject[this.propertyName]=e[t]}_setValue_direct_setNeedsUpdate(e,t){this.targetObject[this.propertyName]=e[t],this.targetObject.needsUpdate=!0}_setValue_direct_setMatrixWorldNeedsUpdate(e,t){this.targetObject[this.propertyName]=e[t],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_array(e,t){let n=this.resolvedProperty;for(let r=0,o=n.length;r!==o;++r)n[r]=e[t++]}_setValue_array_setNeedsUpdate(e,t){let n=this.resolvedProperty;for(let r=0,o=n.length;r!==o;++r)n[r]=e[t++];this.targetObject.needsUpdate=!0}_setValue_array_setMatrixWorldNeedsUpdate(e,t){let n=this.resolvedProperty;for(let r=0,o=n.length;r!==o;++r)n[r]=e[t++];this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_arrayElement(e,t){this.resolvedProperty[this.propertyIndex]=e[t]}_setValue_arrayElement_setNeedsUpdate(e,t){this.resolvedProperty[this.propertyIndex]=e[t],this.targetObject.needsUpdate=!0}_setValue_arrayElement_setMatrixWorldNeedsUpdate(e,t){this.resolvedProperty[this.propertyIndex]=e[t],this.targetObject.matrixWorldNeedsUpdate=!0}_setValue_fromArray(e,t){this.resolvedProperty.fromArray(e,t)}_setValue_fromArray_setNeedsUpdate(e,t){this.resolvedProperty.fromArray(e,t),this.targetObject.needsUpdate=!0}_setValue_fromArray_setMatrixWorldNeedsUpdate(e,t){this.resolvedProperty.fromArray(e,t),this.targetObject.matrixWorldNeedsUpdate=!0}_getValue_unbound(e,t){this.bind(),this.getValue(e,t)}_setValue_unbound(e,t){this.bind(),this.setValue(e,t)}bind(){let e=this.node,t=this.parsedPath,n=t.objectName,r=t.propertyName,o=t.propertyIndex;if(e||(e=i.findNode(this.rootNode,t.nodeName),this.node=e),this.getValue=this._getValue_unavailable,this.setValue=this._setValue_unavailable,!e){console.warn("THREE.PropertyBinding: No target node found for track: "+this.path+".");return}if(n){let h=t.objectIndex;switch(n){case"materials":if(!e.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!e.material.materials){console.error("THREE.PropertyBinding: Can not bind to material.materials as node.material does not have a materials array.",this);return}e=e.material.materials;break;case"bones":if(!e.skeleton){console.error("THREE.PropertyBinding: Can not bind to bones as node does not have a skeleton.",this);return}e=e.skeleton.bones;for(let p=0;p<e.length;p++)if(e[p].name===h){h=p;break}break;case"map":if("map"in e){e=e.map;break}if(!e.material){console.error("THREE.PropertyBinding: Can not bind to material as node does not have a material.",this);return}if(!e.material.map){console.error("THREE.PropertyBinding: Can not bind to material.map as node.material does not have a map.",this);return}e=e.material.map;break;default:if(e[n]===void 0){console.error("THREE.PropertyBinding: Can not bind to objectName of node undefined.",this);return}e=e[n]}if(h!==void 0){if(e[h]===void 0){console.error("THREE.PropertyBinding: Trying to bind to objectIndex of objectName, but is undefined.",this,e);return}e=e[h]}}let c=e[r];if(c===void 0){let h=t.nodeName;console.error("THREE.PropertyBinding: Trying to update property for track: "+h+"."+r+" but it wasn't found.",e);return}let l=this.Versioning.None;this.targetObject=e,e.isMaterial===!0?l=this.Versioning.NeedsUpdate:e.isObject3D===!0&&(l=this.Versioning.MatrixWorldNeedsUpdate);let u=this.BindingType.Direct;if(o!==void 0){if(r==="morphTargetInfluences"){if(!e.geometry){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.",this);return}if(!e.geometry.morphAttributes){console.error("THREE.PropertyBinding: Can not bind to morphTargetInfluences because node does not have a geometry.morphAttributes.",this);return}e.morphTargetDictionary[o]!==void 0&&(o=e.morphTargetDictionary[o])}u=this.BindingType.ArrayElement,this.resolvedProperty=c,this.propertyIndex=o}else c.fromArray!==void 0&&c.toArray!==void 0?(u=this.BindingType.HasFromToArray,this.resolvedProperty=c):Array.isArray(c)?(u=this.BindingType.EntireArray,this.resolvedProperty=c):this.propertyName=r;this.getValue=this.GetterByBindingType[u],this.setValue=this.SetterByBindingTypeAndVersioning[u][l]}unbind(){this.node=null,this.getValue=this._getValue_unbound,this.setValue=this._setValue_unbound}};Ot.Composite=hu;Ot.prototype.BindingType={Direct:0,EntireArray:1,ArrayElement:2,HasFromToArray:3};Ot.prototype.Versioning={None:0,NeedsUpdate:1,MatrixWorldNeedsUpdate:2};Ot.prototype.GetterByBindingType=[Ot.prototype._getValue_direct,Ot.prototype._getValue_array,Ot.prototype._getValue_arrayElement,Ot.prototype._getValue_toArray];Ot.prototype.SetterByBindingTypeAndVersioning=[[Ot.prototype._setValue_direct,Ot.prototype._setValue_direct_setNeedsUpdate,Ot.prototype._setValue_direct_setMatrixWorldNeedsUpdate],[Ot.prototype._setValue_array,Ot.prototype._setValue_array_setNeedsUpdate,Ot.prototype._setValue_array_setMatrixWorldNeedsUpdate],[Ot.prototype._setValue_arrayElement,Ot.prototype._setValue_arrayElement_setNeedsUpdate,Ot.prototype._setValue_arrayElement_setMatrixWorldNeedsUpdate],[Ot.prototype._setValue_fromArray,Ot.prototype._setValue_fromArray_setNeedsUpdate,Ot.prototype._setValue_fromArray_setMatrixWorldNeedsUpdate]];var cE=new Float32Array(1);function Pu(i,e,t,n){let r=bx(n);switch(t){case Su:return i*e;case Wc:return i*e/r.components*r.byteLength;case Xc:return i*e/r.components*r.byteLength;case Mu:return i*e*2/r.components*r.byteLength;case qc:return i*e*2/r.components*r.byteLength;case bu:return i*e*3/r.components*r.byteLength;case Rn:return i*e*4/r.components*r.byteLength;case $c:return i*e*4/r.components*r.byteLength;case Yo:case Zo:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*8;case Jo:case jo:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case Zc:case jc:return Math.max(i,16)*Math.max(e,8)/4;case Yc:case Jc:return Math.max(i,8)*Math.max(e,8)/2;case Kc:case Qc:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*8;case el:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case tl:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case nl:return Math.floor((i+4)/5)*Math.floor((e+3)/4)*16;case il:return Math.floor((i+4)/5)*Math.floor((e+4)/5)*16;case rl:return Math.floor((i+5)/6)*Math.floor((e+4)/5)*16;case sl:return Math.floor((i+5)/6)*Math.floor((e+5)/6)*16;case ol:return Math.floor((i+7)/8)*Math.floor((e+4)/5)*16;case al:return Math.floor((i+7)/8)*Math.floor((e+5)/6)*16;case cl:return Math.floor((i+7)/8)*Math.floor((e+7)/8)*16;case ll:return Math.floor((i+9)/10)*Math.floor((e+4)/5)*16;case hl:return Math.floor((i+9)/10)*Math.floor((e+5)/6)*16;case ul:return Math.floor((i+9)/10)*Math.floor((e+7)/8)*16;case fl:return Math.floor((i+9)/10)*Math.floor((e+9)/10)*16;case dl:return Math.floor((i+11)/12)*Math.floor((e+9)/10)*16;case pl:return Math.floor((i+11)/12)*Math.floor((e+11)/12)*16;case ml:case gl:case _l:return Math.ceil(i/4)*Math.ceil(e/4)*16;case vl:case yl:return Math.ceil(i/4)*Math.ceil(e/4)*8;case xl:case Sl:return Math.ceil(i/4)*Math.ceil(e/4)*16}throw new Error(`Unable to determine texture byte length for ${t} format.`)}function bx(i){switch(i){case fi:case _u:return{byteLength:1,components:1};case ks:case vu:case Bs:return{byteLength:2,components:1};case Hc:case Gc:return{byteLength:2,components:4};case Sr:case Vc:case di:return{byteLength:4,components:1};case yu:case xu:return{byteLength:4,components:3}}throw new Error(`Unknown texture type ${i}.`)}typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("register",{detail:{revision:"180"}}));typeof window<"u"&&(window.__THREE__?console.warn("WARNING: Multiple instances of Three.js being imported."):window.__THREE__="180");function ym(){let i=null,e=!1,t=null,n=null;function r(o,c){t(o,c),n=i.requestAnimationFrame(r)}return{start:function(){e!==!0&&t!==null&&(n=i.requestAnimationFrame(r),e=!0)},stop:function(){i.cancelAnimationFrame(n),e=!1},setAnimationLoop:function(o){t=o},setContext:function(o){i=o}}}function wx(i){let e=new WeakMap;function t(l,u){let h=l.array,p=l.usage,d=h.byteLength,m=i.createBuffer();i.bindBuffer(u,m),i.bufferData(u,h,p),l.onUploadCallback();let g;if(h instanceof Float32Array)g=i.FLOAT;else if(typeof Float16Array<"u"&&h instanceof Float16Array)g=i.HALF_FLOAT;else if(h instanceof Uint16Array)l.isFloat16BufferAttribute?g=i.HALF_FLOAT:g=i.UNSIGNED_SHORT;else if(h instanceof Int16Array)g=i.SHORT;else if(h instanceof Uint32Array)g=i.UNSIGNED_INT;else if(h instanceof Int32Array)g=i.INT;else if(h instanceof Int8Array)g=i.BYTE;else if(h instanceof Uint8Array)g=i.UNSIGNED_BYTE;else if(h instanceof Uint8ClampedArray)g=i.UNSIGNED_BYTE;else throw new Error("THREE.WebGLAttributes: Unsupported buffer data format: "+h);return{buffer:m,type:g,bytesPerElement:h.BYTES_PER_ELEMENT,version:l.version,size:d}}function n(l,u,h){let p=u.array,d=u.updateRanges;if(i.bindBuffer(h,l),d.length===0)i.bufferSubData(h,0,p);else{d.sort((g,x)=>g.start-x.start);let m=0;for(let g=1;g<d.length;g++){let x=d[m],b=d[g];b.start<=x.start+x.count+1?x.count=Math.max(x.count,b.start+b.count-x.start):(++m,d[m]=b)}d.length=m+1;for(let g=0,x=d.length;g<x;g++){let b=d[g];i.bufferSubData(h,b.start*p.BYTES_PER_ELEMENT,p,b.start,b.count)}u.clearUpdateRanges()}u.onUploadCallback()}function r(l){return l.isInterleavedBufferAttribute&&(l=l.data),e.get(l)}function o(l){l.isInterleavedBufferAttribute&&(l=l.data);let u=e.get(l);u&&(i.deleteBuffer(u.buffer),e.delete(l))}function c(l,u){if(l.isInterleavedBufferAttribute&&(l=l.data),l.isGLBufferAttribute){let p=e.get(l);(!p||p.version<l.version)&&e.set(l,{buffer:l.buffer,type:l.type,bytesPerElement:l.elementSize,version:l.version});return}let h=e.get(l);if(h===void 0)e.set(l,t(l,u));else if(h.version<l.version){if(h.size!==l.array.byteLength)throw new Error("THREE.WebGLAttributes: The size of the buffer attribute's array buffer does not match the original size. Resizing buffer attributes is not supported.");n(h.buffer,l,u),h.version=l.version}}return{get:r,remove:o,update:c}}var Ex=`#ifdef USE_ALPHAHASH
	if ( diffuseColor.a < getAlphaHashThreshold( vPosition ) ) discard;
#endif`,Tx=`#ifdef USE_ALPHAHASH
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
#endif`,Ax=`#ifdef USE_ALPHAMAP
	diffuseColor.a *= texture2D( alphaMap, vAlphaMapUv ).g;
#endif`,Cx=`#ifdef USE_ALPHAMAP
	uniform sampler2D alphaMap;
#endif`,Rx=`#ifdef USE_ALPHATEST
	#ifdef ALPHA_TO_COVERAGE
	diffuseColor.a = smoothstep( alphaTest, alphaTest + fwidth( diffuseColor.a ), diffuseColor.a );
	if ( diffuseColor.a == 0.0 ) discard;
	#else
	if ( diffuseColor.a < alphaTest ) discard;
	#endif
#endif`,Px=`#ifdef USE_ALPHATEST
	uniform float alphaTest;
#endif`,Ix=`#ifdef USE_AOMAP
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
#endif`,Dx=`#ifdef USE_AOMAP
	uniform sampler2D aoMap;
	uniform float aoMapIntensity;
#endif`,Fx=`#ifdef USE_BATCHING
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
#endif`,Lx=`#ifdef USE_BATCHING
	mat4 batchingMatrix = getBatchingMatrix( getIndirectIndex( gl_DrawID ) );
#endif`,Ux=`vec3 transformed = vec3( position );
#ifdef USE_ALPHAHASH
	vPosition = vec3( position );
#endif`,Nx=`vec3 objectNormal = vec3( normal );
#ifdef USE_TANGENT
	vec3 objectTangent = vec3( tangent.xyz );
#endif`,Ox=`float G_BlinnPhong_Implicit( ) {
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
} // validated`,kx=`#ifdef USE_IRIDESCENCE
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
#endif`,Bx=`#ifdef USE_BUMPMAP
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
#endif`,zx=`#if NUM_CLIPPING_PLANES > 0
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
#endif`,Vx=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
	uniform vec4 clippingPlanes[ NUM_CLIPPING_PLANES ];
#endif`,Hx=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
#endif`,Gx=`#if NUM_CLIPPING_PLANES > 0
	vClipPosition = - mvPosition.xyz;
#endif`,Wx=`#if defined( USE_COLOR_ALPHA )
	diffuseColor *= vColor;
#elif defined( USE_COLOR )
	diffuseColor.rgb *= vColor;
#endif`,Xx=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR )
	varying vec3 vColor;
#endif`,qx=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR ) || defined( USE_INSTANCING_COLOR ) || defined( USE_BATCHING_COLOR )
	varying vec3 vColor;
#endif`,$x=`#if defined( USE_COLOR_ALPHA )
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
#endif`,Yx=`#define PI 3.141592653589793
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
} // validated`,Zx=`#ifdef ENVMAP_TYPE_CUBE_UV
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
#endif`,Jx=`vec3 transformedNormal = objectNormal;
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
#endif`,jx=`#ifdef USE_DISPLACEMENTMAP
	uniform sampler2D displacementMap;
	uniform float displacementScale;
	uniform float displacementBias;
#endif`,Kx=`#ifdef USE_DISPLACEMENTMAP
	transformed += normalize( objectNormal ) * ( texture2D( displacementMap, vDisplacementMapUv ).x * displacementScale + displacementBias );
#endif`,Qx=`#ifdef USE_EMISSIVEMAP
	vec4 emissiveColor = texture2D( emissiveMap, vEmissiveMapUv );
	#ifdef DECODE_VIDEO_TEXTURE_EMISSIVE
		emissiveColor = sRGBTransferEOTF( emissiveColor );
	#endif
	totalEmissiveRadiance *= emissiveColor.rgb;
#endif`,e1=`#ifdef USE_EMISSIVEMAP
	uniform sampler2D emissiveMap;
#endif`,t1="gl_FragColor = linearToOutputTexel( gl_FragColor );",n1=`vec4 LinearTransferOETF( in vec4 value ) {
	return value;
}
vec4 sRGBTransferEOTF( in vec4 value ) {
	return vec4( mix( pow( value.rgb * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), value.rgb * 0.0773993808, vec3( lessThanEqual( value.rgb, vec3( 0.04045 ) ) ) ), value.a );
}
vec4 sRGBTransferOETF( in vec4 value ) {
	return vec4( mix( pow( value.rgb, vec3( 0.41666 ) ) * 1.055 - vec3( 0.055 ), value.rgb * 12.92, vec3( lessThanEqual( value.rgb, vec3( 0.0031308 ) ) ) ), value.a );
}`,i1=`#ifdef USE_ENVMAP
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
#endif`,r1=`#ifdef USE_ENVMAP
	uniform float envMapIntensity;
	uniform float flipEnvMap;
	uniform mat3 envMapRotation;
	#ifdef ENVMAP_TYPE_CUBE
		uniform samplerCube envMap;
	#else
		uniform sampler2D envMap;
	#endif
	
#endif`,s1=`#ifdef USE_ENVMAP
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
#endif`,o1=`#ifdef USE_ENVMAP
	#if defined( USE_BUMPMAP ) || defined( USE_NORMALMAP ) || defined( PHONG ) || defined( LAMBERT )
		#define ENV_WORLDPOS
	#endif
	#ifdef ENV_WORLDPOS
		
		varying vec3 vWorldPosition;
	#else
		varying vec3 vReflect;
		uniform float refractionRatio;
	#endif
#endif`,a1=`#ifdef USE_ENVMAP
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
#endif`,c1=`#ifdef USE_FOG
	vFogDepth = - mvPosition.z;
#endif`,l1=`#ifdef USE_FOG
	varying float vFogDepth;
#endif`,h1=`#ifdef USE_FOG
	#ifdef FOG_EXP2
		float fogFactor = 1.0 - exp( - fogDensity * fogDensity * vFogDepth * vFogDepth );
	#else
		float fogFactor = smoothstep( fogNear, fogFar, vFogDepth );
	#endif
	gl_FragColor.rgb = mix( gl_FragColor.rgb, fogColor, fogFactor );
#endif`,u1=`#ifdef USE_FOG
	uniform vec3 fogColor;
	varying float vFogDepth;
	#ifdef FOG_EXP2
		uniform float fogDensity;
	#else
		uniform float fogNear;
		uniform float fogFar;
	#endif
#endif`,f1=`#ifdef USE_GRADIENTMAP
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
}`,d1=`#ifdef USE_LIGHTMAP
	uniform sampler2D lightMap;
	uniform float lightMapIntensity;
#endif`,p1=`LambertMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularStrength = specularStrength;`,m1=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Lambert`,g1=`uniform bool receiveShadow;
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
#endif`,_1=`#ifdef USE_ENVMAP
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
#endif`,v1=`ToonMaterial material;
material.diffuseColor = diffuseColor.rgb;`,y1=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Toon`,x1=`BlinnPhongMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularColor = specular;
material.specularShininess = shininess;
material.specularStrength = specularStrength;`,S1=`varying vec3 vViewPosition;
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
#define RE_IndirectDiffuse		RE_IndirectDiffuse_BlinnPhong`,b1=`PhysicalMaterial material;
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
#endif`,M1=`struct PhysicalMaterial {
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
}`,w1=`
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
#endif`,E1=`#if defined( RE_IndirectDiffuse )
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
#endif`,T1=`#if defined( RE_IndirectDiffuse )
	RE_IndirectDiffuse( irradiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif
#if defined( RE_IndirectSpecular )
	RE_IndirectSpecular( radiance, iblIrradiance, clearcoatRadiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif`,A1=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	gl_FragDepth = vIsPerspective == 0.0 ? gl_FragCoord.z : log2( vFragDepth ) * logDepthBufFC * 0.5;
#endif`,C1=`#if defined( USE_LOGARITHMIC_DEPTH_BUFFER )
	uniform float logDepthBufFC;
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,R1=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,P1=`#ifdef USE_LOGARITHMIC_DEPTH_BUFFER
	vFragDepth = 1.0 + gl_Position.w;
	vIsPerspective = float( isPerspectiveMatrix( projectionMatrix ) );
#endif`,I1=`#ifdef USE_MAP
	vec4 sampledDiffuseColor = texture2D( map, vMapUv );
	#ifdef DECODE_VIDEO_TEXTURE
		sampledDiffuseColor = sRGBTransferEOTF( sampledDiffuseColor );
	#endif
	diffuseColor *= sampledDiffuseColor;
#endif`,D1=`#ifdef USE_MAP
	uniform sampler2D map;
#endif`,F1=`#if defined( USE_MAP ) || defined( USE_ALPHAMAP )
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
#endif`,L1=`#if defined( USE_POINTS_UV )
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
#endif`,U1=`float metalnessFactor = metalness;
#ifdef USE_METALNESSMAP
	vec4 texelMetalness = texture2D( metalnessMap, vMetalnessMapUv );
	metalnessFactor *= texelMetalness.b;
#endif`,N1=`#ifdef USE_METALNESSMAP
	uniform sampler2D metalnessMap;
#endif`,O1=`#ifdef USE_INSTANCING_MORPH
	float morphTargetInfluences[ MORPHTARGETS_COUNT ];
	float morphTargetBaseInfluence = texelFetch( morphTexture, ivec2( 0, gl_InstanceID ), 0 ).r;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		morphTargetInfluences[i] =  texelFetch( morphTexture, ivec2( i + 1, gl_InstanceID ), 0 ).r;
	}
#endif`,k1=`#if defined( USE_MORPHCOLORS )
	vColor *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		#if defined( USE_COLOR_ALPHA )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ) * morphTargetInfluences[ i ];
		#elif defined( USE_COLOR )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ).rgb * morphTargetInfluences[ i ];
		#endif
	}
#endif`,B1=`#ifdef USE_MORPHNORMALS
	objectNormal *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) objectNormal += getMorph( gl_VertexID, i, 1 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,z1=`#ifdef USE_MORPHTARGETS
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
#endif`,V1=`#ifdef USE_MORPHTARGETS
	transformed *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) transformed += getMorph( gl_VertexID, i, 0 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,H1=`float faceDirection = gl_FrontFacing ? 1.0 : - 1.0;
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
vec3 nonPerturbedNormal = normal;`,G1=`#ifdef USE_NORMALMAP_OBJECTSPACE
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
#endif`,W1=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,X1=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,q1=`#ifndef FLAT_SHADED
	vNormal = normalize( transformedNormal );
	#ifdef USE_TANGENT
		vTangent = normalize( transformedTangent );
		vBitangent = normalize( cross( vNormal, vTangent ) * tangent.w );
	#endif
#endif`,$1=`#ifdef USE_NORMALMAP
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
#endif`,Y1=`#ifdef USE_CLEARCOAT
	vec3 clearcoatNormal = nonPerturbedNormal;
#endif`,Z1=`#ifdef USE_CLEARCOAT_NORMALMAP
	vec3 clearcoatMapN = texture2D( clearcoatNormalMap, vClearcoatNormalMapUv ).xyz * 2.0 - 1.0;
	clearcoatMapN.xy *= clearcoatNormalScale;
	clearcoatNormal = normalize( tbn2 * clearcoatMapN );
#endif`,J1=`#ifdef USE_CLEARCOATMAP
	uniform sampler2D clearcoatMap;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	uniform sampler2D clearcoatNormalMap;
	uniform vec2 clearcoatNormalScale;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	uniform sampler2D clearcoatRoughnessMap;
#endif`,j1=`#ifdef USE_IRIDESCENCEMAP
	uniform sampler2D iridescenceMap;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	uniform sampler2D iridescenceThicknessMap;
#endif`,K1=`#ifdef OPAQUE
diffuseColor.a = 1.0;
#endif
#ifdef USE_TRANSMISSION
diffuseColor.a *= material.transmissionAlpha;
#endif
gl_FragColor = vec4( outgoingLight, diffuseColor.a );`,Q1=`vec3 packNormalToRGB( const in vec3 normal ) {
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
}`,eS=`#ifdef PREMULTIPLIED_ALPHA
	gl_FragColor.rgb *= gl_FragColor.a;
#endif`,tS=`vec4 mvPosition = vec4( transformed, 1.0 );
#ifdef USE_BATCHING
	mvPosition = batchingMatrix * mvPosition;
#endif
#ifdef USE_INSTANCING
	mvPosition = instanceMatrix * mvPosition;
#endif
mvPosition = modelViewMatrix * mvPosition;
gl_Position = projectionMatrix * mvPosition;`,nS=`#ifdef DITHERING
	gl_FragColor.rgb = dithering( gl_FragColor.rgb );
#endif`,iS=`#ifdef DITHERING
	vec3 dithering( vec3 color ) {
		float grid_position = rand( gl_FragCoord.xy );
		vec3 dither_shift_RGB = vec3( 0.25 / 255.0, -0.25 / 255.0, 0.25 / 255.0 );
		dither_shift_RGB = mix( 2.0 * dither_shift_RGB, -2.0 * dither_shift_RGB, grid_position );
		return color + dither_shift_RGB;
	}
#endif`,rS=`float roughnessFactor = roughness;
#ifdef USE_ROUGHNESSMAP
	vec4 texelRoughness = texture2D( roughnessMap, vRoughnessMapUv );
	roughnessFactor *= texelRoughness.g;
#endif`,sS=`#ifdef USE_ROUGHNESSMAP
	uniform sampler2D roughnessMap;
#endif`,oS=`#if NUM_SPOT_LIGHT_COORDS > 0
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
#endif`,aS=`#if NUM_SPOT_LIGHT_COORDS > 0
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
#endif`,cS=`#if ( defined( USE_SHADOWMAP ) && ( NUM_DIR_LIGHT_SHADOWS > 0 || NUM_POINT_LIGHT_SHADOWS > 0 ) ) || ( NUM_SPOT_LIGHT_COORDS > 0 )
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
#endif`,lS=`float getShadowMask() {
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
}`,hS=`#ifdef USE_SKINNING
	mat4 boneMatX = getBoneMatrix( skinIndex.x );
	mat4 boneMatY = getBoneMatrix( skinIndex.y );
	mat4 boneMatZ = getBoneMatrix( skinIndex.z );
	mat4 boneMatW = getBoneMatrix( skinIndex.w );
#endif`,uS=`#ifdef USE_SKINNING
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
#endif`,fS=`#ifdef USE_SKINNING
	vec4 skinVertex = bindMatrix * vec4( transformed, 1.0 );
	vec4 skinned = vec4( 0.0 );
	skinned += boneMatX * skinVertex * skinWeight.x;
	skinned += boneMatY * skinVertex * skinWeight.y;
	skinned += boneMatZ * skinVertex * skinWeight.z;
	skinned += boneMatW * skinVertex * skinWeight.w;
	transformed = ( bindMatrixInverse * skinned ).xyz;
#endif`,dS=`#ifdef USE_SKINNING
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
#endif`,pS=`float specularStrength;
#ifdef USE_SPECULARMAP
	vec4 texelSpecular = texture2D( specularMap, vSpecularMapUv );
	specularStrength = texelSpecular.r;
#else
	specularStrength = 1.0;
#endif`,mS=`#ifdef USE_SPECULARMAP
	uniform sampler2D specularMap;
#endif`,gS=`#if defined( TONE_MAPPING )
	gl_FragColor.rgb = toneMapping( gl_FragColor.rgb );
#endif`,_S=`#ifndef saturate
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
vec3 CustomToneMapping( vec3 color ) { return color; }`,vS=`#ifdef USE_TRANSMISSION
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
#endif`,yS=`#ifdef USE_TRANSMISSION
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
#endif`,xS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,SS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,bS=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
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
#endif`,MS=`#if defined( USE_ENVMAP ) || defined( DISTANCE ) || defined ( USE_SHADOWMAP ) || defined ( USE_TRANSMISSION ) || NUM_SPOT_LIGHT_COORDS > 0
	vec4 worldPosition = vec4( transformed, 1.0 );
	#ifdef USE_BATCHING
		worldPosition = batchingMatrix * worldPosition;
	#endif
	#ifdef USE_INSTANCING
		worldPosition = instanceMatrix * worldPosition;
	#endif
	worldPosition = modelMatrix * worldPosition;
#endif`,wS=`varying vec2 vUv;
uniform mat3 uvTransform;
void main() {
	vUv = ( uvTransform * vec3( uv, 1 ) ).xy;
	gl_Position = vec4( position.xy, 1.0, 1.0 );
}`,ES=`uniform sampler2D t2D;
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
}`,TS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,AS=`#ifdef ENVMAP_TYPE_CUBE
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
}`,CS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,RS=`uniform samplerCube tCube;
uniform float tFlip;
uniform float opacity;
varying vec3 vWorldDirection;
void main() {
	vec4 texColor = textureCube( tCube, vec3( tFlip * vWorldDirection.x, vWorldDirection.yz ) );
	gl_FragColor = texColor;
	gl_FragColor.a *= opacity;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,PS=`#include <common>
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
}`,IS=`#if DEPTH_PACKING == 3200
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
}`,DS=`#define DISTANCE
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
}`,FS=`#define DISTANCE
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
}`,LS=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
}`,US=`uniform sampler2D tEquirect;
varying vec3 vWorldDirection;
#include <common>
void main() {
	vec3 direction = normalize( vWorldDirection );
	vec2 sampleUV = equirectUv( direction );
	gl_FragColor = texture2D( tEquirect, sampleUV );
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,NS=`uniform float scale;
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
}`,OS=`uniform vec3 diffuse;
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
}`,kS=`#include <common>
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
}`,BS=`uniform vec3 diffuse;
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
}`,zS=`#define LAMBERT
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
}`,VS=`#define LAMBERT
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
}`,HS=`#define MATCAP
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
}`,GS=`#define MATCAP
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
}`,WS=`#define NORMAL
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
}`,XS=`#define NORMAL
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
}`,qS=`#define PHONG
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
}`,$S=`#define PHONG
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
}`,YS=`#define STANDARD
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
}`,ZS=`#define STANDARD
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
}`,JS=`#define TOON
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
}`,jS=`#define TOON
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
}`,KS=`uniform float size;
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
}`,QS=`uniform vec3 diffuse;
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
}`,eb=`#include <common>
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
}`,tb=`uniform vec3 color;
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
}`,nb=`uniform float rotation;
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
}`,ib=`uniform vec3 diffuse;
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
}`,dt={alphahash_fragment:Ex,alphahash_pars_fragment:Tx,alphamap_fragment:Ax,alphamap_pars_fragment:Cx,alphatest_fragment:Rx,alphatest_pars_fragment:Px,aomap_fragment:Ix,aomap_pars_fragment:Dx,batching_pars_vertex:Fx,batching_vertex:Lx,begin_vertex:Ux,beginnormal_vertex:Nx,bsdfs:Ox,iridescence_fragment:kx,bumpmap_pars_fragment:Bx,clipping_planes_fragment:zx,clipping_planes_pars_fragment:Vx,clipping_planes_pars_vertex:Hx,clipping_planes_vertex:Gx,color_fragment:Wx,color_pars_fragment:Xx,color_pars_vertex:qx,color_vertex:$x,common:Yx,cube_uv_reflection_fragment:Zx,defaultnormal_vertex:Jx,displacementmap_pars_vertex:jx,displacementmap_vertex:Kx,emissivemap_fragment:Qx,emissivemap_pars_fragment:e1,colorspace_fragment:t1,colorspace_pars_fragment:n1,envmap_fragment:i1,envmap_common_pars_fragment:r1,envmap_pars_fragment:s1,envmap_pars_vertex:o1,envmap_physical_pars_fragment:_1,envmap_vertex:a1,fog_vertex:c1,fog_pars_vertex:l1,fog_fragment:h1,fog_pars_fragment:u1,gradientmap_pars_fragment:f1,lightmap_pars_fragment:d1,lights_lambert_fragment:p1,lights_lambert_pars_fragment:m1,lights_pars_begin:g1,lights_toon_fragment:v1,lights_toon_pars_fragment:y1,lights_phong_fragment:x1,lights_phong_pars_fragment:S1,lights_physical_fragment:b1,lights_physical_pars_fragment:M1,lights_fragment_begin:w1,lights_fragment_maps:E1,lights_fragment_end:T1,logdepthbuf_fragment:A1,logdepthbuf_pars_fragment:C1,logdepthbuf_pars_vertex:R1,logdepthbuf_vertex:P1,map_fragment:I1,map_pars_fragment:D1,map_particle_fragment:F1,map_particle_pars_fragment:L1,metalnessmap_fragment:U1,metalnessmap_pars_fragment:N1,morphinstance_vertex:O1,morphcolor_vertex:k1,morphnormal_vertex:B1,morphtarget_pars_vertex:z1,morphtarget_vertex:V1,normal_fragment_begin:H1,normal_fragment_maps:G1,normal_pars_fragment:W1,normal_pars_vertex:X1,normal_vertex:q1,normalmap_pars_fragment:$1,clearcoat_normal_fragment_begin:Y1,clearcoat_normal_fragment_maps:Z1,clearcoat_pars_fragment:J1,iridescence_pars_fragment:j1,opaque_fragment:K1,packing:Q1,premultiplied_alpha_fragment:eS,project_vertex:tS,dithering_fragment:nS,dithering_pars_fragment:iS,roughnessmap_fragment:rS,roughnessmap_pars_fragment:sS,shadowmap_pars_fragment:oS,shadowmap_pars_vertex:aS,shadowmap_vertex:cS,shadowmask_pars_fragment:lS,skinbase_vertex:hS,skinning_pars_vertex:uS,skinning_vertex:fS,skinnormal_vertex:dS,specularmap_fragment:pS,specularmap_pars_fragment:mS,tonemapping_fragment:gS,tonemapping_pars_fragment:_S,transmission_fragment:vS,transmission_pars_fragment:yS,uv_pars_fragment:xS,uv_pars_vertex:SS,uv_vertex:bS,worldpos_vertex:MS,background_vert:wS,background_frag:ES,backgroundCube_vert:TS,backgroundCube_frag:AS,cube_vert:CS,cube_frag:RS,depth_vert:PS,depth_frag:IS,distanceRGBA_vert:DS,distanceRGBA_frag:FS,equirect_vert:LS,equirect_frag:US,linedashed_vert:NS,linedashed_frag:OS,meshbasic_vert:kS,meshbasic_frag:BS,meshlambert_vert:zS,meshlambert_frag:VS,meshmatcap_vert:HS,meshmatcap_frag:GS,meshnormal_vert:WS,meshnormal_frag:XS,meshphong_vert:qS,meshphong_frag:$S,meshphysical_vert:YS,meshphysical_frag:ZS,meshtoon_vert:JS,meshtoon_frag:jS,points_vert:KS,points_frag:QS,shadow_vert:eb,shadow_frag:tb,sprite_vert:nb,sprite_frag:ib},Le={common:{diffuse:{value:new Je(16777215)},opacity:{value:1},map:{value:null},mapTransform:{value:new ut},alphaMap:{value:null},alphaMapTransform:{value:new ut},alphaTest:{value:0}},specularmap:{specularMap:{value:null},specularMapTransform:{value:new ut}},envmap:{envMap:{value:null},envMapRotation:{value:new ut},flipEnvMap:{value:-1},reflectivity:{value:1},ior:{value:1.5},refractionRatio:{value:.98}},aomap:{aoMap:{value:null},aoMapIntensity:{value:1},aoMapTransform:{value:new ut}},lightmap:{lightMap:{value:null},lightMapIntensity:{value:1},lightMapTransform:{value:new ut}},bumpmap:{bumpMap:{value:null},bumpMapTransform:{value:new ut},bumpScale:{value:1}},normalmap:{normalMap:{value:null},normalMapTransform:{value:new ut},normalScale:{value:new ft(1,1)}},displacementmap:{displacementMap:{value:null},displacementMapTransform:{value:new ut},displacementScale:{value:1},displacementBias:{value:0}},emissivemap:{emissiveMap:{value:null},emissiveMapTransform:{value:new ut}},metalnessmap:{metalnessMap:{value:null},metalnessMapTransform:{value:new ut}},roughnessmap:{roughnessMap:{value:null},roughnessMapTransform:{value:new ut}},gradientmap:{gradientMap:{value:null}},fog:{fogDensity:{value:25e-5},fogNear:{value:1},fogFar:{value:2e3},fogColor:{value:new Je(16777215)}},lights:{ambientLightColor:{value:[]},lightProbe:{value:[]},directionalLights:{value:[],properties:{direction:{},color:{}}},directionalLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},directionalShadowMap:{value:[]},directionalShadowMatrix:{value:[]},spotLights:{value:[],properties:{color:{},position:{},direction:{},distance:{},coneCos:{},penumbraCos:{},decay:{}}},spotLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},spotLightMap:{value:[]},spotShadowMap:{value:[]},spotLightMatrix:{value:[]},pointLights:{value:[],properties:{color:{},position:{},decay:{},distance:{}}},pointLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{},shadowCameraNear:{},shadowCameraFar:{}}},pointShadowMap:{value:[]},pointShadowMatrix:{value:[]},hemisphereLights:{value:[],properties:{direction:{},skyColor:{},groundColor:{}}},rectAreaLights:{value:[],properties:{color:{},position:{},width:{},height:{}}},ltc_1:{value:null},ltc_2:{value:null}},points:{diffuse:{value:new Je(16777215)},opacity:{value:1},size:{value:1},scale:{value:1},map:{value:null},alphaMap:{value:null},alphaMapTransform:{value:new ut},alphaTest:{value:0},uvTransform:{value:new ut}},sprite:{diffuse:{value:new Je(16777215)},opacity:{value:1},center:{value:new ft(.5,.5)},rotation:{value:0},map:{value:null},mapTransform:{value:new ut},alphaMap:{value:null},alphaMapTransform:{value:new ut},alphaTest:{value:0}}},Ui={basic:{uniforms:mn([Le.common,Le.specularmap,Le.envmap,Le.aomap,Le.lightmap,Le.fog]),vertexShader:dt.meshbasic_vert,fragmentShader:dt.meshbasic_frag},lambert:{uniforms:mn([Le.common,Le.specularmap,Le.envmap,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.fog,Le.lights,{emissive:{value:new Je(0)}}]),vertexShader:dt.meshlambert_vert,fragmentShader:dt.meshlambert_frag},phong:{uniforms:mn([Le.common,Le.specularmap,Le.envmap,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.fog,Le.lights,{emissive:{value:new Je(0)},specular:{value:new Je(1118481)},shininess:{value:30}}]),vertexShader:dt.meshphong_vert,fragmentShader:dt.meshphong_frag},standard:{uniforms:mn([Le.common,Le.envmap,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.roughnessmap,Le.metalnessmap,Le.fog,Le.lights,{emissive:{value:new Je(0)},roughness:{value:1},metalness:{value:0},envMapIntensity:{value:1}}]),vertexShader:dt.meshphysical_vert,fragmentShader:dt.meshphysical_frag},toon:{uniforms:mn([Le.common,Le.aomap,Le.lightmap,Le.emissivemap,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.gradientmap,Le.fog,Le.lights,{emissive:{value:new Je(0)}}]),vertexShader:dt.meshtoon_vert,fragmentShader:dt.meshtoon_frag},matcap:{uniforms:mn([Le.common,Le.bumpmap,Le.normalmap,Le.displacementmap,Le.fog,{matcap:{value:null}}]),vertexShader:dt.meshmatcap_vert,fragmentShader:dt.meshmatcap_frag},points:{uniforms:mn([Le.points,Le.fog]),vertexShader:dt.points_vert,fragmentShader:dt.points_frag},dashed:{uniforms:mn([Le.common,Le.fog,{scale:{value:1},dashSize:{value:1},totalSize:{value:2}}]),vertexShader:dt.linedashed_vert,fragmentShader:dt.linedashed_frag},depth:{uniforms:mn([Le.common,Le.displacementmap]),vertexShader:dt.depth_vert,fragmentShader:dt.depth_frag},normal:{uniforms:mn([Le.common,Le.bumpmap,Le.normalmap,Le.displacementmap,{opacity:{value:1}}]),vertexShader:dt.meshnormal_vert,fragmentShader:dt.meshnormal_frag},sprite:{uniforms:mn([Le.sprite,Le.fog]),vertexShader:dt.sprite_vert,fragmentShader:dt.sprite_frag},background:{uniforms:{uvTransform:{value:new ut},t2D:{value:null},backgroundIntensity:{value:1}},vertexShader:dt.background_vert,fragmentShader:dt.background_frag},backgroundCube:{uniforms:{envMap:{value:null},flipEnvMap:{value:-1},backgroundBlurriness:{value:0},backgroundIntensity:{value:1},backgroundRotation:{value:new ut}},vertexShader:dt.backgroundCube_vert,fragmentShader:dt.backgroundCube_frag},cube:{uniforms:{tCube:{value:null},tFlip:{value:-1},opacity:{value:1}},vertexShader:dt.cube_vert,fragmentShader:dt.cube_frag},equirect:{uniforms:{tEquirect:{value:null}},vertexShader:dt.equirect_vert,fragmentShader:dt.equirect_frag},distanceRGBA:{uniforms:mn([Le.common,Le.displacementmap,{referencePosition:{value:new j},nearDistance:{value:1},farDistance:{value:1e3}}]),vertexShader:dt.distanceRGBA_vert,fragmentShader:dt.distanceRGBA_frag},shadow:{uniforms:mn([Le.lights,Le.fog,{color:{value:new Je(0)},opacity:{value:1}}]),vertexShader:dt.shadow_vert,fragmentShader:dt.shadow_frag}};Ui.physical={uniforms:mn([Ui.standard.uniforms,{clearcoat:{value:0},clearcoatMap:{value:null},clearcoatMapTransform:{value:new ut},clearcoatNormalMap:{value:null},clearcoatNormalMapTransform:{value:new ut},clearcoatNormalScale:{value:new ft(1,1)},clearcoatRoughness:{value:0},clearcoatRoughnessMap:{value:null},clearcoatRoughnessMapTransform:{value:new ut},dispersion:{value:0},iridescence:{value:0},iridescenceMap:{value:null},iridescenceMapTransform:{value:new ut},iridescenceIOR:{value:1.3},iridescenceThicknessMinimum:{value:100},iridescenceThicknessMaximum:{value:400},iridescenceThicknessMap:{value:null},iridescenceThicknessMapTransform:{value:new ut},sheen:{value:0},sheenColor:{value:new Je(0)},sheenColorMap:{value:null},sheenColorMapTransform:{value:new ut},sheenRoughness:{value:1},sheenRoughnessMap:{value:null},sheenRoughnessMapTransform:{value:new ut},transmission:{value:0},transmissionMap:{value:null},transmissionMapTransform:{value:new ut},transmissionSamplerSize:{value:new ft},transmissionSamplerMap:{value:null},thickness:{value:0},thicknessMap:{value:null},thicknessMapTransform:{value:new ut},attenuationDistance:{value:0},attenuationColor:{value:new Je(0)},specularColor:{value:new Je(1,1,1)},specularColorMap:{value:null},specularColorMapTransform:{value:new ut},specularIntensity:{value:1},specularIntensityMap:{value:null},specularIntensityMapTransform:{value:new ut},anisotropyVector:{value:new ft},anisotropyMap:{value:null},anisotropyMapTransform:{value:new ut}}]),vertexShader:dt.meshphysical_vert,fragmentShader:dt.meshphysical_frag};var Ml={r:0,b:0,g:0},Zr=new Sn,rb=new Dt;function sb(i,e,t,n,r,o,c){let l=new Je(0),u=o===!0?0:1,h,p,d=null,m=0,g=null;function x(E){let M=E.isScene===!0?E.background:null;return M&&M.isTexture&&(M=(E.backgroundBlurriness>0?t:e).get(M)),M}function b(E){let M=!1,P=x(E);P===null?v(l,u):P&&P.isColor&&(v(P,1),M=!0);let C=i.xr.getEnvironmentBlendMode();C==="additive"?n.buffers.color.setClear(0,0,0,1,c):C==="alpha-blend"&&n.buffers.color.setClear(0,0,0,0,c),(i.autoClear||M)&&(n.buffers.depth.setTest(!0),n.buffers.depth.setMask(!0),n.buffers.color.setMask(!0),i.clear(i.autoClearColor,i.autoClearDepth,i.autoClearStencil))}function y(E,M){let P=x(M);P&&(P.isCubeTexture||P.mapping===qo)?(p===void 0&&(p=new kt(new _r(1,1,1),new hi({name:"BackgroundCubeMaterial",uniforms:Yr(Ui.backgroundCube.uniforms),vertexShader:Ui.backgroundCube.vertexShader,fragmentShader:Ui.backgroundCube.fragmentShader,side:cn,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),p.geometry.deleteAttribute("normal"),p.geometry.deleteAttribute("uv"),p.onBeforeRender=function(C,O,F){this.matrixWorld.copyPosition(F.matrixWorld)},Object.defineProperty(p.material,"envMap",{get:function(){return this.uniforms.envMap.value}}),r.update(p)),Zr.copy(M.backgroundRotation),Zr.x*=-1,Zr.y*=-1,Zr.z*=-1,P.isCubeTexture&&P.isRenderTargetTexture===!1&&(Zr.y*=-1,Zr.z*=-1),p.material.uniforms.envMap.value=P,p.material.uniforms.flipEnvMap.value=P.isCubeTexture&&P.isRenderTargetTexture===!1?-1:1,p.material.uniforms.backgroundBlurriness.value=M.backgroundBlurriness,p.material.uniforms.backgroundIntensity.value=M.backgroundIntensity,p.material.uniforms.backgroundRotation.value.setFromMatrix4(rb.makeRotationFromEuler(Zr)),p.material.toneMapped=bt.getTransfer(P.colorSpace)!==Pt,(d!==P||m!==P.version||g!==i.toneMapping)&&(p.material.needsUpdate=!0,d=P,m=P.version,g=i.toneMapping),p.layers.enableAll(),E.unshift(p,p.geometry,p.material,0,0,null)):P&&P.isTexture&&(h===void 0&&(h=new kt(new vr(2,2),new hi({name:"BackgroundMaterial",uniforms:Yr(Ui.background.uniforms),vertexShader:Ui.background.vertexShader,fragmentShader:Ui.background.fragmentShader,side:ci,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),h.geometry.deleteAttribute("normal"),Object.defineProperty(h.material,"map",{get:function(){return this.uniforms.t2D.value}}),r.update(h)),h.material.uniforms.t2D.value=P,h.material.uniforms.backgroundIntensity.value=M.backgroundIntensity,h.material.toneMapped=bt.getTransfer(P.colorSpace)!==Pt,P.matrixAutoUpdate===!0&&P.updateMatrix(),h.material.uniforms.uvTransform.value.copy(P.matrix),(d!==P||m!==P.version||g!==i.toneMapping)&&(h.material.needsUpdate=!0,d=P,m=P.version,g=i.toneMapping),h.layers.enableAll(),E.unshift(h,h.geometry,h.material,0,0,null))}function v(E,M){E.getRGB(Ml,Au(i)),n.buffers.color.setClear(Ml.r,Ml.g,Ml.b,M,c)}function T(){p!==void 0&&(p.geometry.dispose(),p.material.dispose(),p=void 0),h!==void 0&&(h.geometry.dispose(),h.material.dispose(),h=void 0)}return{getClearColor:function(){return l},setClearColor:function(E,M=1){l.set(E),u=M,v(l,u)},getClearAlpha:function(){return u},setClearAlpha:function(E){u=E,v(l,u)},render:b,addToRenderList:y,dispose:T}}function ob(i,e){let t=i.getParameter(i.MAX_VERTEX_ATTRIBS),n={},r=m(null),o=r,c=!1;function l(A,B,N,G,X){let Y=!1,q=d(G,N,B);o!==q&&(o=q,h(o.object)),Y=g(A,G,N,X),Y&&x(A,G,N,X),X!==null&&e.update(X,i.ELEMENT_ARRAY_BUFFER),(Y||c)&&(c=!1,M(A,B,N,G),X!==null&&i.bindBuffer(i.ELEMENT_ARRAY_BUFFER,e.get(X).buffer))}function u(){return i.createVertexArray()}function h(A){return i.bindVertexArray(A)}function p(A){return i.deleteVertexArray(A)}function d(A,B,N){let G=N.wireframe===!0,X=n[A.id];X===void 0&&(X={},n[A.id]=X);let Y=X[B.id];Y===void 0&&(Y={},X[B.id]=Y);let q=Y[G];return q===void 0&&(q=m(u()),Y[G]=q),q}function m(A){let B=[],N=[],G=[];for(let X=0;X<t;X++)B[X]=0,N[X]=0,G[X]=0;return{geometry:null,program:null,wireframe:!1,newAttributes:B,enabledAttributes:N,attributeDivisors:G,object:A,attributes:{},index:null}}function g(A,B,N,G){let X=o.attributes,Y=B.attributes,q=0,$=N.getAttributes();for(let H in $)if($[H].location>=0){let re=X[H],ge=Y[H];if(ge===void 0&&(H==="instanceMatrix"&&A.instanceMatrix&&(ge=A.instanceMatrix),H==="instanceColor"&&A.instanceColor&&(ge=A.instanceColor)),re===void 0||re.attribute!==ge||ge&&re.data!==ge.data)return!0;q++}return o.attributesNum!==q||o.index!==G}function x(A,B,N,G){let X={},Y=B.attributes,q=0,$=N.getAttributes();for(let H in $)if($[H].location>=0){let re=Y[H];re===void 0&&(H==="instanceMatrix"&&A.instanceMatrix&&(re=A.instanceMatrix),H==="instanceColor"&&A.instanceColor&&(re=A.instanceColor));let ge={};ge.attribute=re,re&&re.data&&(ge.data=re.data),X[H]=ge,q++}o.attributes=X,o.attributesNum=q,o.index=G}function b(){let A=o.newAttributes;for(let B=0,N=A.length;B<N;B++)A[B]=0}function y(A){v(A,0)}function v(A,B){let N=o.newAttributes,G=o.enabledAttributes,X=o.attributeDivisors;N[A]=1,G[A]===0&&(i.enableVertexAttribArray(A),G[A]=1),X[A]!==B&&(i.vertexAttribDivisor(A,B),X[A]=B)}function T(){let A=o.newAttributes,B=o.enabledAttributes;for(let N=0,G=B.length;N<G;N++)B[N]!==A[N]&&(i.disableVertexAttribArray(N),B[N]=0)}function E(A,B,N,G,X,Y,q){q===!0?i.vertexAttribIPointer(A,B,N,X,Y):i.vertexAttribPointer(A,B,N,G,X,Y)}function M(A,B,N,G){b();let X=G.attributes,Y=N.getAttributes(),q=B.defaultAttributeValues;for(let $ in Y){let H=Y[$];if(H.location>=0){let K=X[$];if(K===void 0&&($==="instanceMatrix"&&A.instanceMatrix&&(K=A.instanceMatrix),$==="instanceColor"&&A.instanceColor&&(K=A.instanceColor)),K!==void 0){let re=K.normalized,ge=K.itemSize,Ne=e.get(K);if(Ne===void 0)continue;let qe=Ne.buffer,ot=Ne.type,et=Ne.bytesPerElement,he=ot===i.INT||ot===i.UNSIGNED_INT||K.gpuType===Vc;if(K.isInterleavedBufferAttribute){let ce=K.data,be=ce.stride,De=K.offset;if(ce.isInstancedInterleavedBuffer){for(let Ce=0;Ce<H.locationSize;Ce++)v(H.location+Ce,ce.meshPerAttribute);A.isInstancedMesh!==!0&&G._maxInstanceCount===void 0&&(G._maxInstanceCount=ce.meshPerAttribute*ce.count)}else for(let Ce=0;Ce<H.locationSize;Ce++)y(H.location+Ce);i.bindBuffer(i.ARRAY_BUFFER,qe);for(let Ce=0;Ce<H.locationSize;Ce++)E(H.location+Ce,ge/H.locationSize,ot,re,be*et,(De+ge/H.locationSize*Ce)*et,he)}else{if(K.isInstancedBufferAttribute){for(let ce=0;ce<H.locationSize;ce++)v(H.location+ce,K.meshPerAttribute);A.isInstancedMesh!==!0&&G._maxInstanceCount===void 0&&(G._maxInstanceCount=K.meshPerAttribute*K.count)}else for(let ce=0;ce<H.locationSize;ce++)y(H.location+ce);i.bindBuffer(i.ARRAY_BUFFER,qe);for(let ce=0;ce<H.locationSize;ce++)E(H.location+ce,ge/H.locationSize,ot,re,ge*et,ge/H.locationSize*ce*et,he)}}else if(q!==void 0){let re=q[$];if(re!==void 0)switch(re.length){case 2:i.vertexAttrib2fv(H.location,re);break;case 3:i.vertexAttrib3fv(H.location,re);break;case 4:i.vertexAttrib4fv(H.location,re);break;default:i.vertexAttrib1fv(H.location,re)}}}}T()}function P(){F();for(let A in n){let B=n[A];for(let N in B){let G=B[N];for(let X in G)p(G[X].object),delete G[X];delete B[N]}delete n[A]}}function C(A){if(n[A.id]===void 0)return;let B=n[A.id];for(let N in B){let G=B[N];for(let X in G)p(G[X].object),delete G[X];delete B[N]}delete n[A.id]}function O(A){for(let B in n){let N=n[B];if(N[A.id]===void 0)continue;let G=N[A.id];for(let X in G)p(G[X].object),delete G[X];delete N[A.id]}}function F(){R(),c=!0,o!==r&&(o=r,h(o.object))}function R(){r.geometry=null,r.program=null,r.wireframe=!1}return{setup:l,reset:F,resetDefaultState:R,dispose:P,releaseStatesOfGeometry:C,releaseStatesOfProgram:O,initAttributes:b,enableAttribute:y,disableUnusedAttributes:T}}function ab(i,e,t){let n;function r(h){n=h}function o(h,p){i.drawArrays(n,h,p),t.update(p,n,1)}function c(h,p,d){d!==0&&(i.drawArraysInstanced(n,h,p,d),t.update(p,n,d))}function l(h,p,d){if(d===0)return;e.get("WEBGL_multi_draw").multiDrawArraysWEBGL(n,h,0,p,0,d);let g=0;for(let x=0;x<d;x++)g+=p[x];t.update(g,n,1)}function u(h,p,d,m){if(d===0)return;let g=e.get("WEBGL_multi_draw");if(g===null)for(let x=0;x<h.length;x++)c(h[x],p[x],m[x]);else{g.multiDrawArraysInstancedWEBGL(n,h,0,p,0,m,0,d);let x=0;for(let b=0;b<d;b++)x+=p[b]*m[b];t.update(x,n,1)}}this.setMode=r,this.render=o,this.renderInstances=c,this.renderMultiDraw=l,this.renderMultiDrawInstances=u}function cb(i,e,t,n){let r;function o(){if(r!==void 0)return r;if(e.has("EXT_texture_filter_anisotropic")===!0){let O=e.get("EXT_texture_filter_anisotropic");r=i.getParameter(O.MAX_TEXTURE_MAX_ANISOTROPY_EXT)}else r=0;return r}function c(O){return!(O!==Rn&&n.convert(O)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_FORMAT))}function l(O){let F=O===Bs&&(e.has("EXT_color_buffer_half_float")||e.has("EXT_color_buffer_float"));return!(O!==fi&&n.convert(O)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_TYPE)&&O!==di&&!F)}function u(O){if(O==="highp"){if(i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.HIGH_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.HIGH_FLOAT).precision>0)return"highp";O="mediump"}return O==="mediump"&&i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.MEDIUM_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.MEDIUM_FLOAT).precision>0?"mediump":"lowp"}let h=t.precision!==void 0?t.precision:"highp",p=u(h);p!==h&&(console.warn("THREE.WebGLRenderer:",h,"not supported, using",p,"instead."),h=p);let d=t.logarithmicDepthBuffer===!0,m=t.reversedDepthBuffer===!0&&e.has("EXT_clip_control"),g=i.getParameter(i.MAX_TEXTURE_IMAGE_UNITS),x=i.getParameter(i.MAX_VERTEX_TEXTURE_IMAGE_UNITS),b=i.getParameter(i.MAX_TEXTURE_SIZE),y=i.getParameter(i.MAX_CUBE_MAP_TEXTURE_SIZE),v=i.getParameter(i.MAX_VERTEX_ATTRIBS),T=i.getParameter(i.MAX_VERTEX_UNIFORM_VECTORS),E=i.getParameter(i.MAX_VARYING_VECTORS),M=i.getParameter(i.MAX_FRAGMENT_UNIFORM_VECTORS),P=x>0,C=i.getParameter(i.MAX_SAMPLES);return{isWebGL2:!0,getMaxAnisotropy:o,getMaxPrecision:u,textureFormatReadable:c,textureTypeReadable:l,precision:h,logarithmicDepthBuffer:d,reversedDepthBuffer:m,maxTextures:g,maxVertexTextures:x,maxTextureSize:b,maxCubemapSize:y,maxAttributes:v,maxVertexUniforms:T,maxVaryings:E,maxFragmentUniforms:M,vertexTextures:P,maxSamples:C}}function lb(i){let e=this,t=null,n=0,r=!1,o=!1,c=new Ri,l=new ut,u={value:null,needsUpdate:!1};this.uniform=u,this.numPlanes=0,this.numIntersection=0,this.init=function(d,m){let g=d.length!==0||m||n!==0||r;return r=m,n=d.length,g},this.beginShadows=function(){o=!0,p(null)},this.endShadows=function(){o=!1},this.setGlobalState=function(d,m){t=p(d,m,0)},this.setState=function(d,m,g){let x=d.clippingPlanes,b=d.clipIntersection,y=d.clipShadows,v=i.get(d);if(!r||x===null||x.length===0||o&&!y)o?p(null):h();else{let T=o?0:n,E=T*4,M=v.clippingState||null;u.value=M,M=p(x,m,E,g);for(let P=0;P!==E;++P)M[P]=t[P];v.clippingState=M,this.numIntersection=b?this.numPlanes:0,this.numPlanes+=T}};function h(){u.value!==t&&(u.value=t,u.needsUpdate=n>0),e.numPlanes=n,e.numIntersection=0}function p(d,m,g,x){let b=d!==null?d.length:0,y=null;if(b!==0){if(y=u.value,x!==!0||y===null){let v=g+b*4,T=m.matrixWorldInverse;l.getNormalMatrix(T),(y===null||y.length<v)&&(y=new Float32Array(v));for(let E=0,M=g;E!==b;++E,M+=4)c.copy(d[E]).applyMatrix4(T,l),c.normal.toArray(y,M),y[M+3]=c.constant}u.value=y,u.needsUpdate=!0}return e.numPlanes=b,e.numIntersection=0,y}}function hb(i){let e=new WeakMap;function t(c,l){return l===kc?c.mapping=qr:l===Bc&&(c.mapping=$r),c}function n(c){if(c&&c.isTexture){let l=c.mapping;if(l===kc||l===Bc)if(e.has(c)){let u=e.get(c).texture;return t(u,c.mapping)}else{let u=c.image;if(u&&u.height>0){let h=new mc(u.height);return h.fromEquirectangularTexture(i,c),e.set(c,h),c.addEventListener("dispose",r),t(h.texture,c.mapping)}else return null}}return c}function r(c){let l=c.target;l.removeEventListener("dispose",r);let u=e.get(l);u!==void 0&&(e.delete(l),u.dispose())}function o(){e=new WeakMap}return{get:n,dispose:o}}var Gs=4,Zp=[.125,.215,.35,.446,.526,.582],Kr=20,Iu=new Wo,Jp=new Je,Du=null,Fu=0,Lu=0,Uu=!1,jr=(1+Math.sqrt(5))/2,Hs=1/jr,jp=[new j(-jr,Hs,0),new j(jr,Hs,0),new j(-Hs,0,jr),new j(Hs,0,jr),new j(0,jr,-Hs),new j(0,jr,Hs),new j(-1,1,-1),new j(1,1,-1),new j(-1,1,1),new j(1,1,1)],ub=new j,Tl=class{constructor(e){this._renderer=e,this._pingPongRenderTarget=null,this._lodMax=0,this._cubeSize=0,this._lodPlanes=[],this._sizeLods=[],this._sigmas=[],this._blurMaterial=null,this._cubemapMaterial=null,this._equirectMaterial=null,this._compileMaterial(this._blurMaterial)}fromScene(e,t=0,n=.1,r=100,o={}){let{size:c=256,position:l=ub}=o;Du=this._renderer.getRenderTarget(),Fu=this._renderer.getActiveCubeFace(),Lu=this._renderer.getActiveMipmapLevel(),Uu=this._renderer.xr.enabled,this._renderer.xr.enabled=!1,this._setSize(c);let u=this._allocateTargets();return u.depthBuffer=!0,this._sceneToCubeUV(e,n,r,u,l),t>0&&this._blur(u,0,0,t),this._applyPMREM(u),this._cleanup(u),u}fromEquirectangular(e,t=null){return this._fromTexture(e,t)}fromCubemap(e,t=null){return this._fromTexture(e,t)}compileCubemapShader(){this._cubemapMaterial===null&&(this._cubemapMaterial=em(),this._compileMaterial(this._cubemapMaterial))}compileEquirectangularShader(){this._equirectMaterial===null&&(this._equirectMaterial=Qp(),this._compileMaterial(this._equirectMaterial))}dispose(){this._dispose(),this._cubemapMaterial!==null&&this._cubemapMaterial.dispose(),this._equirectMaterial!==null&&this._equirectMaterial.dispose()}_setSize(e){this._lodMax=Math.floor(Math.log2(e)),this._cubeSize=Math.pow(2,this._lodMax)}_dispose(){this._blurMaterial!==null&&this._blurMaterial.dispose(),this._pingPongRenderTarget!==null&&this._pingPongRenderTarget.dispose();for(let e=0;e<this._lodPlanes.length;e++)this._lodPlanes[e].dispose()}_cleanup(e){this._renderer.setRenderTarget(Du,Fu,Lu),this._renderer.xr.enabled=Uu,e.scissorTest=!1,wl(e,0,0,e.width,e.height)}_fromTexture(e,t){e.mapping===qr||e.mapping===$r?this._setSize(e.image.length===0?16:e.image[0].width||e.image[0].image.width):this._setSize(e.image.width/4),Du=this._renderer.getRenderTarget(),Fu=this._renderer.getActiveCubeFace(),Lu=this._renderer.getActiveMipmapLevel(),Uu=this._renderer.xr.enabled,this._renderer.xr.enabled=!1;let n=t||this._allocateTargets();return this._textureToCubeUV(e,n),this._applyPMREM(n),this._cleanup(n),n}_allocateTargets(){let e=3*Math.max(this._cubeSize,112),t=4*this._cubeSize,n={magFilter:Bn,minFilter:Bn,generateMipmaps:!1,type:Bs,format:Rn,colorSpace:Gr,depthBuffer:!1},r=Kp(e,t,n);if(this._pingPongRenderTarget===null||this._pingPongRenderTarget.width!==e||this._pingPongRenderTarget.height!==t){this._pingPongRenderTarget!==null&&this._dispose(),this._pingPongRenderTarget=Kp(e,t,n);let{_lodMax:o}=this;({sizeLods:this._sizeLods,lodPlanes:this._lodPlanes,sigmas:this._sigmas}=fb(o)),this._blurMaterial=db(o,e,t)}return r}_compileMaterial(e){let t=new kt(this._lodPlanes[0],e);this._renderer.compile(t,Iu)}_sceneToCubeUV(e,t,n,r,o){let u=new yn(90,1,t,n),h=[1,-1,1,1,1,1],p=[1,1,1,-1,-1,-1],d=this._renderer,m=d.autoClear,g=d.toneMapping;d.getClearColor(Jp),d.toneMapping=er,d.autoClear=!1,d.state.buffers.depth.getReversed()&&(d.setRenderTarget(r),d.clearDepth(),d.setRenderTarget(null));let b=new li({name:"PMREM.Background",side:cn,depthWrite:!1,depthTest:!1}),y=new kt(new _r,b),v=!1,T=e.background;T?T.isColor&&(b.color.copy(T),e.background=null,v=!0):(b.color.copy(Jp),v=!0);for(let E=0;E<6;E++){let M=E%3;M===0?(u.up.set(0,h[E],0),u.position.set(o.x,o.y,o.z),u.lookAt(o.x+p[E],o.y,o.z)):M===1?(u.up.set(0,0,h[E]),u.position.set(o.x,o.y,o.z),u.lookAt(o.x,o.y+p[E],o.z)):(u.up.set(0,h[E],0),u.position.set(o.x,o.y,o.z),u.lookAt(o.x,o.y,o.z+p[E]));let P=this._cubeSize;wl(r,M*P,E>2?P:0,P,P),d.setRenderTarget(r),v&&d.render(y,u),d.render(e,u)}y.geometry.dispose(),y.material.dispose(),d.toneMapping=g,d.autoClear=m,e.background=T}_textureToCubeUV(e,t){let n=this._renderer,r=e.mapping===qr||e.mapping===$r;r?(this._cubemapMaterial===null&&(this._cubemapMaterial=em()),this._cubemapMaterial.uniforms.flipEnvMap.value=e.isRenderTargetTexture===!1?-1:1):this._equirectMaterial===null&&(this._equirectMaterial=Qp());let o=r?this._cubemapMaterial:this._equirectMaterial,c=new kt(this._lodPlanes[0],o),l=o.uniforms;l.envMap.value=e;let u=this._cubeSize;wl(t,0,0,3*u,2*u),n.setRenderTarget(t),n.render(c,Iu)}_applyPMREM(e){let t=this._renderer,n=t.autoClear;t.autoClear=!1;let r=this._lodPlanes.length;for(let o=1;o<r;o++){let c=Math.sqrt(this._sigmas[o]*this._sigmas[o]-this._sigmas[o-1]*this._sigmas[o-1]),l=jp[(r-o-1)%jp.length];this._blur(e,o-1,o,c,l)}t.autoClear=n}_blur(e,t,n,r,o){let c=this._pingPongRenderTarget;this._halfBlur(e,c,t,n,r,"latitudinal",o),this._halfBlur(c,e,n,n,r,"longitudinal",o)}_halfBlur(e,t,n,r,o,c,l){let u=this._renderer,h=this._blurMaterial;c!=="latitudinal"&&c!=="longitudinal"&&console.error("blur direction must be either latitudinal or longitudinal!");let p=3,d=new kt(this._lodPlanes[r],h),m=h.uniforms,g=this._sizeLods[n]-1,x=isFinite(o)?Math.PI/(2*g):2*Math.PI/(2*Kr-1),b=o/x,y=isFinite(o)?1+Math.floor(p*b):Kr;y>Kr&&console.warn(`sigmaRadians, ${o}, is too large and will clip, as it requested ${y} samples when the maximum is set to ${Kr}`);let v=[],T=0;for(let O=0;O<Kr;++O){let F=O/b,R=Math.exp(-F*F/2);v.push(R),O===0?T+=R:O<y&&(T+=2*R)}for(let O=0;O<v.length;O++)v[O]=v[O]/T;m.envMap.value=e.texture,m.samples.value=y,m.weights.value=v,m.latitudinal.value=c==="latitudinal",l&&(m.poleAxis.value=l);let{_lodMax:E}=this;m.dTheta.value=x,m.mipInt.value=E-n;let M=this._sizeLods[r],P=3*M*(r>E-Gs?r-E+Gs:0),C=4*(this._cubeSize-M);wl(t,P,C,3*M,2*M),u.setRenderTarget(t),u.render(d,Iu)}};function fb(i){let e=[],t=[],n=[],r=i,o=i-Gs+1+Zp.length;for(let c=0;c<o;c++){let l=Math.pow(2,r);t.push(l);let u=1/l;c>i-Gs?u=Zp[c-i+Gs-1]:c===0&&(u=0),n.push(u);let h=1/(l-2),p=-h,d=1+h,m=[p,p,d,p,d,d,p,p,d,d,p,d],g=6,x=6,b=3,y=2,v=1,T=new Float32Array(b*x*g),E=new Float32Array(y*x*g),M=new Float32Array(v*x*g);for(let C=0;C<g;C++){let O=C%3*2/3-1,F=C>2?0:-1,R=[O,F,0,O+2/3,F,0,O+2/3,F+1,0,O,F,0,O+2/3,F+1,0,O,F+1,0];T.set(R,b*x*C),E.set(m,y*x*C);let A=[C,C,C,C,C,C];M.set(A,v*x*C)}let P=new zt;P.setAttribute("position",new An(T,b)),P.setAttribute("uv",new An(E,y)),P.setAttribute("faceIndex",new An(M,v)),e.push(P),r>Gs&&r--}return{lodPlanes:e,sizeLods:t,sigmas:n}}function Kp(i,e,t){let n=new Pi(i,e,t);return n.texture.mapping=qo,n.texture.name="PMREM.cubeUv",n.scissorTest=!0,n}function wl(i,e,t,n,r){i.viewport.set(e,t,n,r),i.scissor.set(e,t,n,r)}function db(i,e,t){let n=new Float32Array(Kr),r=new j(0,1,0);return new hi({name:"SphericalGaussianBlur",defines:{n:Kr,CUBEUV_TEXEL_WIDTH:1/e,CUBEUV_TEXEL_HEIGHT:1/t,CUBEUV_MAX_MIP:`${i}.0`},uniforms:{envMap:{value:null},samples:{value:1},weights:{value:n},latitudinal:{value:!1},dTheta:{value:0},mipInt:{value:0},poleAxis:{value:r}},vertexShader:Xu(),fragmentShader:`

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
		`,blending:Qi,depthTest:!1,depthWrite:!1})}function Qp(){return new hi({name:"EquirectangularToCubeUV",uniforms:{envMap:{value:null}},vertexShader:Xu(),fragmentShader:`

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
		`,blending:Qi,depthTest:!1,depthWrite:!1})}function em(){return new hi({name:"CubemapToCubeUV",uniforms:{envMap:{value:null},flipEnvMap:{value:-1}},vertexShader:Xu(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			uniform float flipEnvMap;

			varying vec3 vOutputDirection;

			uniform samplerCube envMap;

			void main() {

				gl_FragColor = textureCube( envMap, vec3( flipEnvMap * vOutputDirection.x, vOutputDirection.yz ) );

			}
		`,blending:Qi,depthTest:!1,depthWrite:!1})}function Xu(){return`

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
	`}function pb(i){let e=new WeakMap,t=null;function n(l){if(l&&l.isTexture){let u=l.mapping,h=u===kc||u===Bc,p=u===qr||u===$r;if(h||p){let d=e.get(l),m=d!==void 0?d.texture.pmremVersion:0;if(l.isRenderTargetTexture&&l.pmremVersion!==m)return t===null&&(t=new Tl(i)),d=h?t.fromEquirectangular(l,d):t.fromCubemap(l,d),d.texture.pmremVersion=l.pmremVersion,e.set(l,d),d.texture;if(d!==void 0)return d.texture;{let g=l.image;return h&&g&&g.height>0||p&&g&&r(g)?(t===null&&(t=new Tl(i)),d=h?t.fromEquirectangular(l):t.fromCubemap(l),d.texture.pmremVersion=l.pmremVersion,e.set(l,d),l.addEventListener("dispose",o),d.texture):null}}}return l}function r(l){let u=0,h=6;for(let p=0;p<h;p++)l[p]!==void 0&&u++;return u===h}function o(l){let u=l.target;u.removeEventListener("dispose",o);let h=e.get(u);h!==void 0&&(e.delete(u),h.dispose())}function c(){e=new WeakMap,t!==null&&(t.dispose(),t=null)}return{get:n,dispose:c}}function mb(i){let e={};function t(n){if(e[n]!==void 0)return e[n];let r;switch(n){case"WEBGL_depth_texture":r=i.getExtension("WEBGL_depth_texture")||i.getExtension("MOZ_WEBGL_depth_texture")||i.getExtension("WEBKIT_WEBGL_depth_texture");break;case"EXT_texture_filter_anisotropic":r=i.getExtension("EXT_texture_filter_anisotropic")||i.getExtension("MOZ_EXT_texture_filter_anisotropic")||i.getExtension("WEBKIT_EXT_texture_filter_anisotropic");break;case"WEBGL_compressed_texture_s3tc":r=i.getExtension("WEBGL_compressed_texture_s3tc")||i.getExtension("MOZ_WEBGL_compressed_texture_s3tc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_s3tc");break;case"WEBGL_compressed_texture_pvrtc":r=i.getExtension("WEBGL_compressed_texture_pvrtc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_pvrtc");break;default:r=i.getExtension(n)}return e[n]=r,r}return{has:function(n){return t(n)!==null},init:function(){t("EXT_color_buffer_float"),t("WEBGL_clip_cull_distance"),t("OES_texture_float_linear"),t("EXT_color_buffer_half_float"),t("WEBGL_multisampled_render_to_texture"),t("WEBGL_render_shared_exponent")},get:function(n){let r=t(n);return r===null&&Ds("THREE.WebGLRenderer: "+n+" extension not supported."),r}}}function gb(i,e,t,n){let r={},o=new WeakMap;function c(d){let m=d.target;m.index!==null&&e.remove(m.index);for(let x in m.attributes)e.remove(m.attributes[x]);m.removeEventListener("dispose",c),delete r[m.id];let g=o.get(m);g&&(e.remove(g),o.delete(m)),n.releaseStatesOfGeometry(m),m.isInstancedBufferGeometry===!0&&delete m._maxInstanceCount,t.memory.geometries--}function l(d,m){return r[m.id]===!0||(m.addEventListener("dispose",c),r[m.id]=!0,t.memory.geometries++),m}function u(d){let m=d.attributes;for(let g in m)e.update(m[g],i.ARRAY_BUFFER)}function h(d){let m=[],g=d.index,x=d.attributes.position,b=0;if(g!==null){let T=g.array;b=g.version;for(let E=0,M=T.length;E<M;E+=3){let P=T[E+0],C=T[E+1],O=T[E+2];m.push(P,C,C,O,O,P)}}else if(x!==void 0){let T=x.array;b=x.version;for(let E=0,M=T.length/3-1;E<M;E+=3){let P=E+0,C=E+1,O=E+2;m.push(P,C,C,O,O,P)}}else return;let y=new(Tu(m)?Co:Ao)(m,1);y.version=b;let v=o.get(d);v&&e.remove(v),o.set(d,y)}function p(d){let m=o.get(d);if(m){let g=d.index;g!==null&&m.version<g.version&&h(d)}else h(d);return o.get(d)}return{get:l,update:u,getWireframeAttribute:p}}function _b(i,e,t){let n;function r(m){n=m}let o,c;function l(m){o=m.type,c=m.bytesPerElement}function u(m,g){i.drawElements(n,g,o,m*c),t.update(g,n,1)}function h(m,g,x){x!==0&&(i.drawElementsInstanced(n,g,o,m*c,x),t.update(g,n,x))}function p(m,g,x){if(x===0)return;e.get("WEBGL_multi_draw").multiDrawElementsWEBGL(n,g,0,o,m,0,x);let y=0;for(let v=0;v<x;v++)y+=g[v];t.update(y,n,1)}function d(m,g,x,b){if(x===0)return;let y=e.get("WEBGL_multi_draw");if(y===null)for(let v=0;v<m.length;v++)h(m[v]/c,g[v],b[v]);else{y.multiDrawElementsInstancedWEBGL(n,g,0,o,m,0,b,0,x);let v=0;for(let T=0;T<x;T++)v+=g[T]*b[T];t.update(v,n,1)}}this.setMode=r,this.setIndex=l,this.render=u,this.renderInstances=h,this.renderMultiDraw=p,this.renderMultiDrawInstances=d}function vb(i){let e={geometries:0,textures:0},t={frame:0,calls:0,triangles:0,points:0,lines:0};function n(o,c,l){switch(t.calls++,c){case i.TRIANGLES:t.triangles+=l*(o/3);break;case i.LINES:t.lines+=l*(o/2);break;case i.LINE_STRIP:t.lines+=l*(o-1);break;case i.LINE_LOOP:t.lines+=l*o;break;case i.POINTS:t.points+=l*o;break;default:console.error("THREE.WebGLInfo: Unknown draw mode:",c);break}}function r(){t.calls=0,t.triangles=0,t.points=0,t.lines=0}return{memory:e,render:t,programs:null,autoReset:!0,reset:r,update:n}}function yb(i,e,t){let n=new WeakMap,r=new Rt;function o(c,l,u){let h=c.morphTargetInfluences,p=l.morphAttributes.position||l.morphAttributes.normal||l.morphAttributes.color,d=p!==void 0?p.length:0,m=n.get(l);if(m===void 0||m.count!==d){let R=function(){O.dispose(),n.delete(l),l.removeEventListener("dispose",R)};m!==void 0&&m.texture.dispose();let g=l.morphAttributes.position!==void 0,x=l.morphAttributes.normal!==void 0,b=l.morphAttributes.color!==void 0,y=l.morphAttributes.position||[],v=l.morphAttributes.normal||[],T=l.morphAttributes.color||[],E=0;g===!0&&(E=1),x===!0&&(E=2),b===!0&&(E=3);let M=l.attributes.position.count*E,P=1;M>e.maxTextureSize&&(P=Math.ceil(M/e.maxTextureSize),M=e.maxTextureSize);let C=new Float32Array(M*P*4*d),O=new wo(C,M,P,d);O.type=di,O.needsUpdate=!0;let F=E*4;for(let A=0;A<d;A++){let B=y[A],N=v[A],G=T[A],X=M*P*4*A;for(let Y=0;Y<B.count;Y++){let q=Y*F;g===!0&&(r.fromBufferAttribute(B,Y),C[X+q+0]=r.x,C[X+q+1]=r.y,C[X+q+2]=r.z,C[X+q+3]=0),x===!0&&(r.fromBufferAttribute(N,Y),C[X+q+4]=r.x,C[X+q+5]=r.y,C[X+q+6]=r.z,C[X+q+7]=0),b===!0&&(r.fromBufferAttribute(G,Y),C[X+q+8]=r.x,C[X+q+9]=r.y,C[X+q+10]=r.z,C[X+q+11]=G.itemSize===4?r.w:1)}}m={count:d,texture:O,size:new ft(M,P)},n.set(l,m),l.addEventListener("dispose",R)}if(c.isInstancedMesh===!0&&c.morphTexture!==null)u.getUniforms().setValue(i,"morphTexture",c.morphTexture,t);else{let g=0;for(let b=0;b<h.length;b++)g+=h[b];let x=l.morphTargetsRelative?1:1-g;u.getUniforms().setValue(i,"morphTargetBaseInfluence",x),u.getUniforms().setValue(i,"morphTargetInfluences",h)}u.getUniforms().setValue(i,"morphTargetsTexture",m.texture,t),u.getUniforms().setValue(i,"morphTargetsTextureSize",m.size)}return{update:o}}function xb(i,e,t,n){let r=new WeakMap;function o(u){let h=n.render.frame,p=u.geometry,d=e.get(u,p);if(r.get(d)!==h&&(e.update(d),r.set(d,h)),u.isInstancedMesh&&(u.hasEventListener("dispose",l)===!1&&u.addEventListener("dispose",l),r.get(u)!==h&&(t.update(u.instanceMatrix,i.ARRAY_BUFFER),u.instanceColor!==null&&t.update(u.instanceColor,i.ARRAY_BUFFER),r.set(u,h))),u.isSkinnedMesh){let m=u.skeleton;r.get(m)!==h&&(m.update(),r.set(m,h))}return d}function c(){r=new WeakMap}function l(u){let h=u.target;h.removeEventListener("dispose",l),t.remove(h.instanceMatrix),h.instanceColor!==null&&t.remove(h.instanceColor)}return{update:o,dispose:c}}var xm=new xn,tm=new Uo(1,1),Sm=new wo,bm=new dc,Mm=new Po,nm=[],im=[],rm=new Float32Array(16),sm=new Float32Array(9),om=new Float32Array(4);function Xs(i,e,t){let n=i[0];if(n<=0||n>0)return i;let r=e*t,o=nm[r];if(o===void 0&&(o=new Float32Array(r),nm[r]=o),e!==0){n.toArray(o,0);for(let c=1,l=0;c!==e;++c)l+=t,i[c].toArray(o,l)}return o}function $t(i,e){if(i.length!==e.length)return!1;for(let t=0,n=i.length;t<n;t++)if(i[t]!==e[t])return!1;return!0}function Yt(i,e){for(let t=0,n=e.length;t<n;t++)i[t]=e[t]}function Al(i,e){let t=im[e];t===void 0&&(t=new Int32Array(e),im[e]=t);for(let n=0;n!==e;++n)t[n]=i.allocateTextureUnit();return t}function Sb(i,e){let t=this.cache;t[0]!==e&&(i.uniform1f(this.addr,e),t[0]=e)}function bb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2f(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if($t(t,e))return;i.uniform2fv(this.addr,e),Yt(t,e)}}function Mb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3f(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else if(e.r!==void 0)(t[0]!==e.r||t[1]!==e.g||t[2]!==e.b)&&(i.uniform3f(this.addr,e.r,e.g,e.b),t[0]=e.r,t[1]=e.g,t[2]=e.b);else{if($t(t,e))return;i.uniform3fv(this.addr,e),Yt(t,e)}}function wb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4f(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if($t(t,e))return;i.uniform4fv(this.addr,e),Yt(t,e)}}function Eb(i,e){let t=this.cache,n=e.elements;if(n===void 0){if($t(t,e))return;i.uniformMatrix2fv(this.addr,!1,e),Yt(t,e)}else{if($t(t,n))return;om.set(n),i.uniformMatrix2fv(this.addr,!1,om),Yt(t,n)}}function Tb(i,e){let t=this.cache,n=e.elements;if(n===void 0){if($t(t,e))return;i.uniformMatrix3fv(this.addr,!1,e),Yt(t,e)}else{if($t(t,n))return;sm.set(n),i.uniformMatrix3fv(this.addr,!1,sm),Yt(t,n)}}function Ab(i,e){let t=this.cache,n=e.elements;if(n===void 0){if($t(t,e))return;i.uniformMatrix4fv(this.addr,!1,e),Yt(t,e)}else{if($t(t,n))return;rm.set(n),i.uniformMatrix4fv(this.addr,!1,rm),Yt(t,n)}}function Cb(i,e){let t=this.cache;t[0]!==e&&(i.uniform1i(this.addr,e),t[0]=e)}function Rb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2i(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if($t(t,e))return;i.uniform2iv(this.addr,e),Yt(t,e)}}function Pb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3i(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else{if($t(t,e))return;i.uniform3iv(this.addr,e),Yt(t,e)}}function Ib(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4i(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if($t(t,e))return;i.uniform4iv(this.addr,e),Yt(t,e)}}function Db(i,e){let t=this.cache;t[0]!==e&&(i.uniform1ui(this.addr,e),t[0]=e)}function Fb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2ui(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if($t(t,e))return;i.uniform2uiv(this.addr,e),Yt(t,e)}}function Lb(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3ui(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else{if($t(t,e))return;i.uniform3uiv(this.addr,e),Yt(t,e)}}function Ub(i,e){let t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4ui(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if($t(t,e))return;i.uniform4uiv(this.addr,e),Yt(t,e)}}function Nb(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r);let o;this.type===i.SAMPLER_2D_SHADOW?(tm.compareFunction=wu,o=tm):o=xm,t.setTexture2D(e||o,r)}function Ob(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),t.setTexture3D(e||bm,r)}function kb(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),t.setTextureCube(e||Mm,r)}function Bb(i,e,t){let n=this.cache,r=t.allocateTextureUnit();n[0]!==r&&(i.uniform1i(this.addr,r),n[0]=r),t.setTexture2DArray(e||Sm,r)}function zb(i){switch(i){case 5126:return Sb;case 35664:return bb;case 35665:return Mb;case 35666:return wb;case 35674:return Eb;case 35675:return Tb;case 35676:return Ab;case 5124:case 35670:return Cb;case 35667:case 35671:return Rb;case 35668:case 35672:return Pb;case 35669:case 35673:return Ib;case 5125:return Db;case 36294:return Fb;case 36295:return Lb;case 36296:return Ub;case 35678:case 36198:case 36298:case 36306:case 35682:return Nb;case 35679:case 36299:case 36307:return Ob;case 35680:case 36300:case 36308:case 36293:return kb;case 36289:case 36303:case 36311:case 36292:return Bb}}function Vb(i,e){i.uniform1fv(this.addr,e)}function Hb(i,e){let t=Xs(e,this.size,2);i.uniform2fv(this.addr,t)}function Gb(i,e){let t=Xs(e,this.size,3);i.uniform3fv(this.addr,t)}function Wb(i,e){let t=Xs(e,this.size,4);i.uniform4fv(this.addr,t)}function Xb(i,e){let t=Xs(e,this.size,4);i.uniformMatrix2fv(this.addr,!1,t)}function qb(i,e){let t=Xs(e,this.size,9);i.uniformMatrix3fv(this.addr,!1,t)}function $b(i,e){let t=Xs(e,this.size,16);i.uniformMatrix4fv(this.addr,!1,t)}function Yb(i,e){i.uniform1iv(this.addr,e)}function Zb(i,e){i.uniform2iv(this.addr,e)}function Jb(i,e){i.uniform3iv(this.addr,e)}function jb(i,e){i.uniform4iv(this.addr,e)}function Kb(i,e){i.uniform1uiv(this.addr,e)}function Qb(i,e){i.uniform2uiv(this.addr,e)}function eM(i,e){i.uniform3uiv(this.addr,e)}function tM(i,e){i.uniform4uiv(this.addr,e)}function nM(i,e,t){let n=this.cache,r=e.length,o=Al(t,r);$t(n,o)||(i.uniform1iv(this.addr,o),Yt(n,o));for(let c=0;c!==r;++c)t.setTexture2D(e[c]||xm,o[c])}function iM(i,e,t){let n=this.cache,r=e.length,o=Al(t,r);$t(n,o)||(i.uniform1iv(this.addr,o),Yt(n,o));for(let c=0;c!==r;++c)t.setTexture3D(e[c]||bm,o[c])}function rM(i,e,t){let n=this.cache,r=e.length,o=Al(t,r);$t(n,o)||(i.uniform1iv(this.addr,o),Yt(n,o));for(let c=0;c!==r;++c)t.setTextureCube(e[c]||Mm,o[c])}function sM(i,e,t){let n=this.cache,r=e.length,o=Al(t,r);$t(n,o)||(i.uniform1iv(this.addr,o),Yt(n,o));for(let c=0;c!==r;++c)t.setTexture2DArray(e[c]||Sm,o[c])}function oM(i){switch(i){case 5126:return Vb;case 35664:return Hb;case 35665:return Gb;case 35666:return Wb;case 35674:return Xb;case 35675:return qb;case 35676:return $b;case 5124:case 35670:return Yb;case 35667:case 35671:return Zb;case 35668:case 35672:return Jb;case 35669:case 35673:return jb;case 5125:return Kb;case 36294:return Qb;case 36295:return eM;case 36296:return tM;case 35678:case 36198:case 36298:case 36306:case 35682:return nM;case 35679:case 36299:case 36307:return iM;case 35680:case 36300:case 36308:case 36293:return rM;case 36289:case 36303:case 36311:case 36292:return sM}}var Ou=class{constructor(e,t,n){this.id=e,this.addr=n,this.cache=[],this.type=t.type,this.setValue=zb(t.type)}},ku=class{constructor(e,t,n){this.id=e,this.addr=n,this.cache=[],this.type=t.type,this.size=t.size,this.setValue=oM(t.type)}},Bu=class{constructor(e){this.id=e,this.seq=[],this.map={}}setValue(e,t,n){let r=this.seq;for(let o=0,c=r.length;o!==c;++o){let l=r[o];l.setValue(e,t[l.id],n)}}},Nu=/(\w+)(\])?(\[|\.)?/g;function am(i,e){i.seq.push(e),i.map[e.id]=e}function aM(i,e,t){let n=i.name,r=n.length;for(Nu.lastIndex=0;;){let o=Nu.exec(n),c=Nu.lastIndex,l=o[1],u=o[2]==="]",h=o[3];if(u&&(l=l|0),h===void 0||h==="["&&c+2===r){am(t,h===void 0?new Ou(l,i,e):new ku(l,i,e));break}else{let d=t.map[l];d===void 0&&(d=new Bu(l),am(t,d)),t=d}}}var Ws=class{constructor(e,t){this.seq=[],this.map={};let n=e.getProgramParameter(t,e.ACTIVE_UNIFORMS);for(let r=0;r<n;++r){let o=e.getActiveUniform(t,r),c=e.getUniformLocation(t,o.name);aM(o,c,this)}}setValue(e,t,n,r){let o=this.map[t];o!==void 0&&o.setValue(e,n,r)}setOptional(e,t,n){let r=t[n];r!==void 0&&this.setValue(e,n,r)}static upload(e,t,n,r){for(let o=0,c=t.length;o!==c;++o){let l=t[o],u=n[l.id];u.needsUpdate!==!1&&l.setValue(e,u.value,r)}}static seqWithValue(e,t){let n=[];for(let r=0,o=e.length;r!==o;++r){let c=e[r];c.id in t&&n.push(c)}return n}};function cm(i,e,t){let n=i.createShader(e);return i.shaderSource(n,t),i.compileShader(n),n}var cM=37297,lM=0;function hM(i,e){let t=i.split(`
`),n=[],r=Math.max(e-6,0),o=Math.min(e+6,t.length);for(let c=r;c<o;c++){let l=c+1;n.push(`${l===e?">":" "} ${l}: ${t[c]}`)}return n.join(`
`)}var lm=new ut;function uM(i){bt._getMatrix(lm,bt.workingColorSpace,i);let e=`mat3( ${lm.elements.map(t=>t.toFixed(4))} )`;switch(bt.getTransfer(i)){case So:return[e,"LinearTransferOETF"];case Pt:return[e,"sRGBTransferOETF"];default:return console.warn("THREE.WebGLProgram: Unsupported color space: ",i),[e,"LinearTransferOETF"]}}function hm(i,e,t){let n=i.getShaderParameter(e,i.COMPILE_STATUS),o=(i.getShaderInfoLog(e)||"").trim();if(n&&o==="")return"";let c=/ERROR: 0:(\d+)/.exec(o);if(c){let l=parseInt(c[1]);return t.toUpperCase()+`

`+o+`

`+hM(i.getShaderSource(e),l)}else return o}function fM(i,e){let t=uM(e);return[`vec4 ${i}( vec4 value ) {`,`	return ${t[1]}( vec4( value.rgb * ${t[0]}, value.a ) );`,"}"].join(`
`)}function dM(i,e){let t;switch(e){case Tp:t="Linear";break;case Ap:t="Reinhard";break;case Cp:t="Cineon";break;case Rp:t="ACESFilmic";break;case Ip:t="AgX";break;case Dp:t="Neutral";break;case Pp:t="Custom";break;default:console.warn("THREE.WebGLProgram: Unsupported toneMapping:",e),t="Linear"}return"vec3 "+i+"( vec3 color ) { return "+t+"ToneMapping( color ); }"}var El=new j;function pM(){bt.getLuminanceCoefficients(El);let i=El.x.toFixed(4),e=El.y.toFixed(4),t=El.z.toFixed(4);return["float luminance( const in vec3 rgb ) {",`	const vec3 weights = vec3( ${i}, ${e}, ${t} );`,"	return dot( weights, rgb );","}"].join(`
`)}function mM(i){return[i.extensionClipCullDistance?"#extension GL_ANGLE_clip_cull_distance : require":"",i.extensionMultiDraw?"#extension GL_ANGLE_multi_draw : require":""].filter(Qo).join(`
`)}function gM(i){let e=[];for(let t in i){let n=i[t];n!==!1&&e.push("#define "+t+" "+n)}return e.join(`
`)}function _M(i,e){let t={},n=i.getProgramParameter(e,i.ACTIVE_ATTRIBUTES);for(let r=0;r<n;r++){let o=i.getActiveAttrib(e,r),c=o.name,l=1;o.type===i.FLOAT_MAT2&&(l=2),o.type===i.FLOAT_MAT3&&(l=3),o.type===i.FLOAT_MAT4&&(l=4),t[c]={type:o.type,location:i.getAttribLocation(e,c),locationSize:l}}return t}function Qo(i){return i!==""}function um(i,e){let t=e.numSpotLightShadows+e.numSpotLightMaps-e.numSpotLightShadowsWithMaps;return i.replace(/NUM_DIR_LIGHTS/g,e.numDirLights).replace(/NUM_SPOT_LIGHTS/g,e.numSpotLights).replace(/NUM_SPOT_LIGHT_MAPS/g,e.numSpotLightMaps).replace(/NUM_SPOT_LIGHT_COORDS/g,t).replace(/NUM_RECT_AREA_LIGHTS/g,e.numRectAreaLights).replace(/NUM_POINT_LIGHTS/g,e.numPointLights).replace(/NUM_HEMI_LIGHTS/g,e.numHemiLights).replace(/NUM_DIR_LIGHT_SHADOWS/g,e.numDirLightShadows).replace(/NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS/g,e.numSpotLightShadowsWithMaps).replace(/NUM_SPOT_LIGHT_SHADOWS/g,e.numSpotLightShadows).replace(/NUM_POINT_LIGHT_SHADOWS/g,e.numPointLightShadows)}function fm(i,e){return i.replace(/NUM_CLIPPING_PLANES/g,e.numClippingPlanes).replace(/UNION_CLIPPING_PLANES/g,e.numClippingPlanes-e.numClipIntersection)}var vM=/^[ \t]*#include +<([\w\d./]+)>/gm;function zu(i){return i.replace(vM,xM)}var yM=new Map;function xM(i,e){let t=dt[e];if(t===void 0){let n=yM.get(e);if(n!==void 0)t=dt[n],console.warn('THREE.WebGLRenderer: Shader chunk "%s" has been deprecated. Use "%s" instead.',e,n);else throw new Error("Can not resolve #include <"+e+">")}return zu(t)}var SM=/#pragma unroll_loop_start\s+for\s*\(\s*int\s+i\s*=\s*(\d+)\s*;\s*i\s*<\s*(\d+)\s*;\s*i\s*\+\+\s*\)\s*{([\s\S]+?)}\s+#pragma unroll_loop_end/g;function dm(i){return i.replace(SM,bM)}function bM(i,e,t,n){let r="";for(let o=parseInt(e);o<parseInt(t);o++)r+=n.replace(/\[\s*i\s*\]/g,"[ "+o+" ]").replace(/UNROLLED_LOOP_INDEX/g,o);return r}function pm(i){let e=`precision ${i.precision} float;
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
#define LOW_PRECISION`),e}function MM(i){let e="SHADOWMAP_TYPE_BASIC";return i.shadowMapType===fu?e="SHADOWMAP_TYPE_PCF":i.shadowMapType===sp?e="SHADOWMAP_TYPE_PCF_SOFT":i.shadowMapType===Fi&&(e="SHADOWMAP_TYPE_VSM"),e}function wM(i){let e="ENVMAP_TYPE_CUBE";if(i.envMap)switch(i.envMapMode){case qr:case $r:e="ENVMAP_TYPE_CUBE";break;case qo:e="ENVMAP_TYPE_CUBE_UV";break}return e}function EM(i){let e="ENVMAP_MODE_REFLECTION";return i.envMap&&i.envMapMode===$r&&(e="ENVMAP_MODE_REFRACTION"),e}function TM(i){let e="ENVMAP_BLENDING_NONE";if(i.envMap)switch(i.combine){case Oc:e="ENVMAP_BLENDING_MULTIPLY";break;case wp:e="ENVMAP_BLENDING_MIX";break;case Ep:e="ENVMAP_BLENDING_ADD";break}return e}function AM(i){let e=i.envMapCubeUVHeight;if(e===null)return null;let t=Math.log2(e)-2,n=1/e;return{texelWidth:1/(3*Math.max(Math.pow(2,t),112)),texelHeight:n,maxMip:t}}function CM(i,e,t,n){let r=i.getContext(),o=t.defines,c=t.vertexShader,l=t.fragmentShader,u=MM(t),h=wM(t),p=EM(t),d=TM(t),m=AM(t),g=mM(t),x=gM(o),b=r.createProgram(),y,v,T=t.glslVersion?"#version "+t.glslVersion+`
`:"";t.isRawShaderMaterial?(y=["#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x].filter(Qo).join(`
`),y.length>0&&(y+=`
`),v=["#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x].filter(Qo).join(`
`),v.length>0&&(v+=`
`)):(y=[pm(t),"#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x,t.extensionClipCullDistance?"#define USE_CLIP_DISTANCE":"",t.batching?"#define USE_BATCHING":"",t.batchingColor?"#define USE_BATCHING_COLOR":"",t.instancing?"#define USE_INSTANCING":"",t.instancingColor?"#define USE_INSTANCING_COLOR":"",t.instancingMorph?"#define USE_INSTANCING_MORPH":"",t.useFog&&t.fog?"#define USE_FOG":"",t.useFog&&t.fogExp2?"#define FOG_EXP2":"",t.map?"#define USE_MAP":"",t.envMap?"#define USE_ENVMAP":"",t.envMap?"#define "+p:"",t.lightMap?"#define USE_LIGHTMAP":"",t.aoMap?"#define USE_AOMAP":"",t.bumpMap?"#define USE_BUMPMAP":"",t.normalMap?"#define USE_NORMALMAP":"",t.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",t.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",t.displacementMap?"#define USE_DISPLACEMENTMAP":"",t.emissiveMap?"#define USE_EMISSIVEMAP":"",t.anisotropy?"#define USE_ANISOTROPY":"",t.anisotropyMap?"#define USE_ANISOTROPYMAP":"",t.clearcoatMap?"#define USE_CLEARCOATMAP":"",t.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",t.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",t.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",t.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",t.specularMap?"#define USE_SPECULARMAP":"",t.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",t.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",t.roughnessMap?"#define USE_ROUGHNESSMAP":"",t.metalnessMap?"#define USE_METALNESSMAP":"",t.alphaMap?"#define USE_ALPHAMAP":"",t.alphaHash?"#define USE_ALPHAHASH":"",t.transmission?"#define USE_TRANSMISSION":"",t.transmissionMap?"#define USE_TRANSMISSIONMAP":"",t.thicknessMap?"#define USE_THICKNESSMAP":"",t.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",t.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",t.mapUv?"#define MAP_UV "+t.mapUv:"",t.alphaMapUv?"#define ALPHAMAP_UV "+t.alphaMapUv:"",t.lightMapUv?"#define LIGHTMAP_UV "+t.lightMapUv:"",t.aoMapUv?"#define AOMAP_UV "+t.aoMapUv:"",t.emissiveMapUv?"#define EMISSIVEMAP_UV "+t.emissiveMapUv:"",t.bumpMapUv?"#define BUMPMAP_UV "+t.bumpMapUv:"",t.normalMapUv?"#define NORMALMAP_UV "+t.normalMapUv:"",t.displacementMapUv?"#define DISPLACEMENTMAP_UV "+t.displacementMapUv:"",t.metalnessMapUv?"#define METALNESSMAP_UV "+t.metalnessMapUv:"",t.roughnessMapUv?"#define ROUGHNESSMAP_UV "+t.roughnessMapUv:"",t.anisotropyMapUv?"#define ANISOTROPYMAP_UV "+t.anisotropyMapUv:"",t.clearcoatMapUv?"#define CLEARCOATMAP_UV "+t.clearcoatMapUv:"",t.clearcoatNormalMapUv?"#define CLEARCOAT_NORMALMAP_UV "+t.clearcoatNormalMapUv:"",t.clearcoatRoughnessMapUv?"#define CLEARCOAT_ROUGHNESSMAP_UV "+t.clearcoatRoughnessMapUv:"",t.iridescenceMapUv?"#define IRIDESCENCEMAP_UV "+t.iridescenceMapUv:"",t.iridescenceThicknessMapUv?"#define IRIDESCENCE_THICKNESSMAP_UV "+t.iridescenceThicknessMapUv:"",t.sheenColorMapUv?"#define SHEEN_COLORMAP_UV "+t.sheenColorMapUv:"",t.sheenRoughnessMapUv?"#define SHEEN_ROUGHNESSMAP_UV "+t.sheenRoughnessMapUv:"",t.specularMapUv?"#define SPECULARMAP_UV "+t.specularMapUv:"",t.specularColorMapUv?"#define SPECULAR_COLORMAP_UV "+t.specularColorMapUv:"",t.specularIntensityMapUv?"#define SPECULAR_INTENSITYMAP_UV "+t.specularIntensityMapUv:"",t.transmissionMapUv?"#define TRANSMISSIONMAP_UV "+t.transmissionMapUv:"",t.thicknessMapUv?"#define THICKNESSMAP_UV "+t.thicknessMapUv:"",t.vertexTangents&&t.flatShading===!1?"#define USE_TANGENT":"",t.vertexColors?"#define USE_COLOR":"",t.vertexAlphas?"#define USE_COLOR_ALPHA":"",t.vertexUv1s?"#define USE_UV1":"",t.vertexUv2s?"#define USE_UV2":"",t.vertexUv3s?"#define USE_UV3":"",t.pointsUvs?"#define USE_POINTS_UV":"",t.flatShading?"#define FLAT_SHADED":"",t.skinning?"#define USE_SKINNING":"",t.morphTargets?"#define USE_MORPHTARGETS":"",t.morphNormals&&t.flatShading===!1?"#define USE_MORPHNORMALS":"",t.morphColors?"#define USE_MORPHCOLORS":"",t.morphTargetsCount>0?"#define MORPHTARGETS_TEXTURE_STRIDE "+t.morphTextureStride:"",t.morphTargetsCount>0?"#define MORPHTARGETS_COUNT "+t.morphTargetsCount:"",t.doubleSided?"#define DOUBLE_SIDED":"",t.flipSided?"#define FLIP_SIDED":"",t.shadowMapEnabled?"#define USE_SHADOWMAP":"",t.shadowMapEnabled?"#define "+u:"",t.sizeAttenuation?"#define USE_SIZEATTENUATION":"",t.numLightProbes>0?"#define USE_LIGHT_PROBES":"",t.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",t.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 modelMatrix;","uniform mat4 modelViewMatrix;","uniform mat4 projectionMatrix;","uniform mat4 viewMatrix;","uniform mat3 normalMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;","#ifdef USE_INSTANCING","	attribute mat4 instanceMatrix;","#endif","#ifdef USE_INSTANCING_COLOR","	attribute vec3 instanceColor;","#endif","#ifdef USE_INSTANCING_MORPH","	uniform sampler2D morphTexture;","#endif","attribute vec3 position;","attribute vec3 normal;","attribute vec2 uv;","#ifdef USE_UV1","	attribute vec2 uv1;","#endif","#ifdef USE_UV2","	attribute vec2 uv2;","#endif","#ifdef USE_UV3","	attribute vec2 uv3;","#endif","#ifdef USE_TANGENT","	attribute vec4 tangent;","#endif","#if defined( USE_COLOR_ALPHA )","	attribute vec4 color;","#elif defined( USE_COLOR )","	attribute vec3 color;","#endif","#ifdef USE_SKINNING","	attribute vec4 skinIndex;","	attribute vec4 skinWeight;","#endif",`
`].filter(Qo).join(`
`),v=[pm(t),"#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,x,t.useFog&&t.fog?"#define USE_FOG":"",t.useFog&&t.fogExp2?"#define FOG_EXP2":"",t.alphaToCoverage?"#define ALPHA_TO_COVERAGE":"",t.map?"#define USE_MAP":"",t.matcap?"#define USE_MATCAP":"",t.envMap?"#define USE_ENVMAP":"",t.envMap?"#define "+h:"",t.envMap?"#define "+p:"",t.envMap?"#define "+d:"",m?"#define CUBEUV_TEXEL_WIDTH "+m.texelWidth:"",m?"#define CUBEUV_TEXEL_HEIGHT "+m.texelHeight:"",m?"#define CUBEUV_MAX_MIP "+m.maxMip+".0":"",t.lightMap?"#define USE_LIGHTMAP":"",t.aoMap?"#define USE_AOMAP":"",t.bumpMap?"#define USE_BUMPMAP":"",t.normalMap?"#define USE_NORMALMAP":"",t.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",t.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",t.emissiveMap?"#define USE_EMISSIVEMAP":"",t.anisotropy?"#define USE_ANISOTROPY":"",t.anisotropyMap?"#define USE_ANISOTROPYMAP":"",t.clearcoat?"#define USE_CLEARCOAT":"",t.clearcoatMap?"#define USE_CLEARCOATMAP":"",t.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",t.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",t.dispersion?"#define USE_DISPERSION":"",t.iridescence?"#define USE_IRIDESCENCE":"",t.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",t.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",t.specularMap?"#define USE_SPECULARMAP":"",t.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",t.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",t.roughnessMap?"#define USE_ROUGHNESSMAP":"",t.metalnessMap?"#define USE_METALNESSMAP":"",t.alphaMap?"#define USE_ALPHAMAP":"",t.alphaTest?"#define USE_ALPHATEST":"",t.alphaHash?"#define USE_ALPHAHASH":"",t.sheen?"#define USE_SHEEN":"",t.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",t.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",t.transmission?"#define USE_TRANSMISSION":"",t.transmissionMap?"#define USE_TRANSMISSIONMAP":"",t.thicknessMap?"#define USE_THICKNESSMAP":"",t.vertexTangents&&t.flatShading===!1?"#define USE_TANGENT":"",t.vertexColors||t.instancingColor||t.batchingColor?"#define USE_COLOR":"",t.vertexAlphas?"#define USE_COLOR_ALPHA":"",t.vertexUv1s?"#define USE_UV1":"",t.vertexUv2s?"#define USE_UV2":"",t.vertexUv3s?"#define USE_UV3":"",t.pointsUvs?"#define USE_POINTS_UV":"",t.gradientMap?"#define USE_GRADIENTMAP":"",t.flatShading?"#define FLAT_SHADED":"",t.doubleSided?"#define DOUBLE_SIDED":"",t.flipSided?"#define FLIP_SIDED":"",t.shadowMapEnabled?"#define USE_SHADOWMAP":"",t.shadowMapEnabled?"#define "+u:"",t.premultipliedAlpha?"#define PREMULTIPLIED_ALPHA":"",t.numLightProbes>0?"#define USE_LIGHT_PROBES":"",t.decodeVideoTexture?"#define DECODE_VIDEO_TEXTURE":"",t.decodeVideoTextureEmissive?"#define DECODE_VIDEO_TEXTURE_EMISSIVE":"",t.logarithmicDepthBuffer?"#define USE_LOGARITHMIC_DEPTH_BUFFER":"",t.reversedDepthBuffer?"#define USE_REVERSED_DEPTH_BUFFER":"","uniform mat4 viewMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;",t.toneMapping!==er?"#define TONE_MAPPING":"",t.toneMapping!==er?dt.tonemapping_pars_fragment:"",t.toneMapping!==er?dM("toneMapping",t.toneMapping):"",t.dithering?"#define DITHERING":"",t.opaque?"#define OPAQUE":"",dt.colorspace_pars_fragment,fM("linearToOutputTexel",t.outputColorSpace),pM(),t.useDepthPacking?"#define DEPTH_PACKING "+t.depthPacking:"",`
`].filter(Qo).join(`
`)),c=zu(c),c=um(c,t),c=fm(c,t),l=zu(l),l=um(l,t),l=fm(l,t),c=dm(c),l=dm(l),t.isRawShaderMaterial!==!0&&(T=`#version 300 es
`,y=[g,"#define attribute in","#define varying out","#define texture2D texture"].join(`
`)+`
`+y,v=["#define varying in",t.glslVersion===Eu?"":"layout(location = 0) out highp vec4 pc_fragColor;",t.glslVersion===Eu?"":"#define gl_FragColor pc_fragColor","#define gl_FragDepthEXT gl_FragDepth","#define texture2D texture","#define textureCube texture","#define texture2DProj textureProj","#define texture2DLodEXT textureLod","#define texture2DProjLodEXT textureProjLod","#define textureCubeLodEXT textureLod","#define texture2DGradEXT textureGrad","#define texture2DProjGradEXT textureProjGrad","#define textureCubeGradEXT textureGrad"].join(`
`)+`
`+v);let E=T+y+c,M=T+v+l,P=cm(r,r.VERTEX_SHADER,E),C=cm(r,r.FRAGMENT_SHADER,M);r.attachShader(b,P),r.attachShader(b,C),t.index0AttributeName!==void 0?r.bindAttribLocation(b,0,t.index0AttributeName):t.morphTargets===!0&&r.bindAttribLocation(b,0,"position"),r.linkProgram(b);function O(B){if(i.debug.checkShaderErrors){let N=r.getProgramInfoLog(b)||"",G=r.getShaderInfoLog(P)||"",X=r.getShaderInfoLog(C)||"",Y=N.trim(),q=G.trim(),$=X.trim(),H=!0,K=!0;if(r.getProgramParameter(b,r.LINK_STATUS)===!1)if(H=!1,typeof i.debug.onShaderError=="function")i.debug.onShaderError(r,b,P,C);else{let re=hm(r,P,"vertex"),ge=hm(r,C,"fragment");console.error("THREE.WebGLProgram: Shader Error "+r.getError()+" - VALIDATE_STATUS "+r.getProgramParameter(b,r.VALIDATE_STATUS)+`

Material Name: `+B.name+`
Material Type: `+B.type+`

Program Info Log: `+Y+`
`+re+`
`+ge)}else Y!==""?console.warn("THREE.WebGLProgram: Program Info Log:",Y):(q===""||$==="")&&(K=!1);K&&(B.diagnostics={runnable:H,programLog:Y,vertexShader:{log:q,prefix:y},fragmentShader:{log:$,prefix:v}})}r.deleteShader(P),r.deleteShader(C),F=new Ws(r,b),R=_M(r,b)}let F;this.getUniforms=function(){return F===void 0&&O(this),F};let R;this.getAttributes=function(){return R===void 0&&O(this),R};let A=t.rendererExtensionParallelShaderCompile===!1;return this.isReady=function(){return A===!1&&(A=r.getProgramParameter(b,cM)),A},this.destroy=function(){n.releaseStatesOfProgram(this),r.deleteProgram(b),this.program=void 0},this.type=t.shaderType,this.name=t.shaderName,this.id=lM++,this.cacheKey=e,this.usedTimes=1,this.program=b,this.vertexShader=P,this.fragmentShader=C,this}var RM=0,Vu=class{constructor(){this.shaderCache=new Map,this.materialCache=new Map}update(e){let t=e.vertexShader,n=e.fragmentShader,r=this._getShaderStage(t),o=this._getShaderStage(n),c=this._getShaderCacheForMaterial(e);return c.has(r)===!1&&(c.add(r),r.usedTimes++),c.has(o)===!1&&(c.add(o),o.usedTimes++),this}remove(e){let t=this.materialCache.get(e);for(let n of t)n.usedTimes--,n.usedTimes===0&&this.shaderCache.delete(n.code);return this.materialCache.delete(e),this}getVertexShaderID(e){return this._getShaderStage(e.vertexShader).id}getFragmentShaderID(e){return this._getShaderStage(e.fragmentShader).id}dispose(){this.shaderCache.clear(),this.materialCache.clear()}_getShaderCacheForMaterial(e){let t=this.materialCache,n=t.get(e);return n===void 0&&(n=new Set,t.set(e,n)),n}_getShaderStage(e){let t=this.shaderCache,n=t.get(e);return n===void 0&&(n=new Hu(e),t.set(e,n)),n}},Hu=class{constructor(e){this.id=RM++,this.code=e,this.usedTimes=0}};function PM(i,e,t,n,r,o,c){let l=new To,u=new Vu,h=new Set,p=[],d=r.logarithmicDepthBuffer,m=r.vertexTextures,g=r.precision,x={MeshDepthMaterial:"depth",MeshDistanceMaterial:"distanceRGBA",MeshNormalMaterial:"normal",MeshBasicMaterial:"basic",MeshLambertMaterial:"lambert",MeshPhongMaterial:"phong",MeshToonMaterial:"toon",MeshStandardMaterial:"physical",MeshPhysicalMaterial:"physical",MeshMatcapMaterial:"matcap",LineBasicMaterial:"basic",LineDashedMaterial:"dashed",PointsMaterial:"points",ShadowMaterial:"shadow",SpriteMaterial:"sprite"};function b(R){return h.add(R),R===0?"uv":`uv${R}`}function y(R,A,B,N,G){let X=N.fog,Y=G.geometry,q=R.isMeshStandardMaterial?N.environment:null,$=(R.isMeshStandardMaterial?t:e).get(R.envMap||q),H=$&&$.mapping===qo?$.image.height:null,K=x[R.type];R.precision!==null&&(g=r.getMaxPrecision(R.precision),g!==R.precision&&console.warn("THREE.WebGLProgram.getParameters:",R.precision,"not supported, using",g,"instead."));let re=Y.morphAttributes.position||Y.morphAttributes.normal||Y.morphAttributes.color,ge=re!==void 0?re.length:0,Ne=0;Y.morphAttributes.position!==void 0&&(Ne=1),Y.morphAttributes.normal!==void 0&&(Ne=2),Y.morphAttributes.color!==void 0&&(Ne=3);let qe,ot,et,he;if(K){let pt=Ui[K];qe=pt.vertexShader,ot=pt.fragmentShader}else qe=R.vertexShader,ot=R.fragmentShader,u.update(R),et=u.getVertexShaderID(R),he=u.getFragmentShaderID(R);let ce=i.getRenderTarget(),be=i.state.buffers.depth.getReversed(),De=G.isInstancedMesh===!0,Ce=G.isBatchedMesh===!0,me=!!R.map,Pe=!!R.matcap,W=!!$,at=!!R.aoMap,Ge=!!R.lightMap,je=!!R.bumpMap,ze=!!R.normalMap,At=!!R.displacementMap,Be=!!R.emissiveMap,ht=!!R.metalnessMap,Vt=!!R.roughnessMap,Ct=R.anisotropy>0,V=R.clearcoat>0,U=R.dispersion>0,ie=R.iridescence>0,pe=R.sheen>0,ye=R.transmission>0,oe=Ct&&!!R.anisotropyMap,ke=V&&!!R.clearcoatMap,Ae=V&&!!R.clearcoatNormalMap,$e=V&&!!R.clearcoatRoughnessMap,Ye=ie&&!!R.iridescenceMap,Te=ie&&!!R.iridescenceThicknessMap,Ue=pe&&!!R.sheenColorMap,rt=pe&&!!R.sheenRoughnessMap,Ze=!!R.specularMap,Fe=!!R.specularColorMap,ct=!!R.specularIntensityMap,Z=ye&&!!R.transmissionMap,Ee=ye&&!!R.thicknessMap,Re=!!R.gradientMap,He=!!R.alphaMap,Me=R.alphaTest>0,_e=!!R.alphaHash,Ve=!!R.extensions,se=er;R.toneMapped&&(ce===null||ce.isXRRenderTarget===!0)&&(se=i.toneMapping);let ue={shaderID:K,shaderType:R.type,shaderName:R.name,vertexShader:qe,fragmentShader:ot,defines:R.defines,customVertexShaderID:et,customFragmentShaderID:he,isRawShaderMaterial:R.isRawShaderMaterial===!0,glslVersion:R.glslVersion,precision:g,batching:Ce,batchingColor:Ce&&G._colorsTexture!==null,instancing:De,instancingColor:De&&G.instanceColor!==null,instancingMorph:De&&G.morphTexture!==null,supportsVertexTextures:m,outputColorSpace:ce===null?i.outputColorSpace:ce.isXRRenderTarget===!0?ce.texture.colorSpace:Gr,alphaToCoverage:!!R.alphaToCoverage,map:me,matcap:Pe,envMap:W,envMapMode:W&&$.mapping,envMapCubeUVHeight:H,aoMap:at,lightMap:Ge,bumpMap:je,normalMap:ze,displacementMap:m&&At,emissiveMap:Be,normalMapObjectSpace:ze&&R.normalMapType===Np,normalMapTangentSpace:ze&&R.normalMapType===bl,metalnessMap:ht,roughnessMap:Vt,anisotropy:Ct,anisotropyMap:oe,clearcoat:V,clearcoatMap:ke,clearcoatNormalMap:Ae,clearcoatRoughnessMap:$e,dispersion:U,iridescence:ie,iridescenceMap:Ye,iridescenceThicknessMap:Te,sheen:pe,sheenColorMap:Ue,sheenRoughnessMap:rt,specularMap:Ze,specularColorMap:Fe,specularIntensityMap:ct,transmission:ye,transmissionMap:Z,thicknessMap:Ee,gradientMap:Re,opaque:R.transparent===!1&&R.blending===Vr&&R.alphaToCoverage===!1,alphaMap:He,alphaTest:Me,alphaHash:_e,combine:R.combine,mapUv:me&&b(R.map.channel),aoMapUv:at&&b(R.aoMap.channel),lightMapUv:Ge&&b(R.lightMap.channel),bumpMapUv:je&&b(R.bumpMap.channel),normalMapUv:ze&&b(R.normalMap.channel),displacementMapUv:At&&b(R.displacementMap.channel),emissiveMapUv:Be&&b(R.emissiveMap.channel),metalnessMapUv:ht&&b(R.metalnessMap.channel),roughnessMapUv:Vt&&b(R.roughnessMap.channel),anisotropyMapUv:oe&&b(R.anisotropyMap.channel),clearcoatMapUv:ke&&b(R.clearcoatMap.channel),clearcoatNormalMapUv:Ae&&b(R.clearcoatNormalMap.channel),clearcoatRoughnessMapUv:$e&&b(R.clearcoatRoughnessMap.channel),iridescenceMapUv:Ye&&b(R.iridescenceMap.channel),iridescenceThicknessMapUv:Te&&b(R.iridescenceThicknessMap.channel),sheenColorMapUv:Ue&&b(R.sheenColorMap.channel),sheenRoughnessMapUv:rt&&b(R.sheenRoughnessMap.channel),specularMapUv:Ze&&b(R.specularMap.channel),specularColorMapUv:Fe&&b(R.specularColorMap.channel),specularIntensityMapUv:ct&&b(R.specularIntensityMap.channel),transmissionMapUv:Z&&b(R.transmissionMap.channel),thicknessMapUv:Ee&&b(R.thicknessMap.channel),alphaMapUv:He&&b(R.alphaMap.channel),vertexTangents:!!Y.attributes.tangent&&(ze||Ct),vertexColors:R.vertexColors,vertexAlphas:R.vertexColors===!0&&!!Y.attributes.color&&Y.attributes.color.itemSize===4,pointsUvs:G.isPoints===!0&&!!Y.attributes.uv&&(me||He),fog:!!X,useFog:R.fog===!0,fogExp2:!!X&&X.isFogExp2,flatShading:R.flatShading===!0&&R.wireframe===!1,sizeAttenuation:R.sizeAttenuation===!0,logarithmicDepthBuffer:d,reversedDepthBuffer:be,skinning:G.isSkinnedMesh===!0,morphTargets:Y.morphAttributes.position!==void 0,morphNormals:Y.morphAttributes.normal!==void 0,morphColors:Y.morphAttributes.color!==void 0,morphTargetsCount:ge,morphTextureStride:Ne,numDirLights:A.directional.length,numPointLights:A.point.length,numSpotLights:A.spot.length,numSpotLightMaps:A.spotLightMap.length,numRectAreaLights:A.rectArea.length,numHemiLights:A.hemi.length,numDirLightShadows:A.directionalShadowMap.length,numPointLightShadows:A.pointShadowMap.length,numSpotLightShadows:A.spotShadowMap.length,numSpotLightShadowsWithMaps:A.numSpotLightShadowsWithMaps,numLightProbes:A.numLightProbes,numClippingPlanes:c.numPlanes,numClipIntersection:c.numIntersection,dithering:R.dithering,shadowMapEnabled:i.shadowMap.enabled&&B.length>0,shadowMapType:i.shadowMap.type,toneMapping:se,decodeVideoTexture:me&&R.map.isVideoTexture===!0&&bt.getTransfer(R.map.colorSpace)===Pt,decodeVideoTextureEmissive:Be&&R.emissiveMap.isVideoTexture===!0&&bt.getTransfer(R.emissiveMap.colorSpace)===Pt,premultipliedAlpha:R.premultipliedAlpha,doubleSided:R.side===bn,flipSided:R.side===cn,useDepthPacking:R.depthPacking>=0,depthPacking:R.depthPacking||0,index0AttributeName:R.index0AttributeName,extensionClipCullDistance:Ve&&R.extensions.clipCullDistance===!0&&n.has("WEBGL_clip_cull_distance"),extensionMultiDraw:(Ve&&R.extensions.multiDraw===!0||Ce)&&n.has("WEBGL_multi_draw"),rendererExtensionParallelShaderCompile:n.has("KHR_parallel_shader_compile"),customProgramCacheKey:R.customProgramCacheKey()};return ue.vertexUv1s=h.has(1),ue.vertexUv2s=h.has(2),ue.vertexUv3s=h.has(3),h.clear(),ue}function v(R){let A=[];if(R.shaderID?A.push(R.shaderID):(A.push(R.customVertexShaderID),A.push(R.customFragmentShaderID)),R.defines!==void 0)for(let B in R.defines)A.push(B),A.push(R.defines[B]);return R.isRawShaderMaterial===!1&&(T(A,R),E(A,R),A.push(i.outputColorSpace)),A.push(R.customProgramCacheKey),A.join()}function T(R,A){R.push(A.precision),R.push(A.outputColorSpace),R.push(A.envMapMode),R.push(A.envMapCubeUVHeight),R.push(A.mapUv),R.push(A.alphaMapUv),R.push(A.lightMapUv),R.push(A.aoMapUv),R.push(A.bumpMapUv),R.push(A.normalMapUv),R.push(A.displacementMapUv),R.push(A.emissiveMapUv),R.push(A.metalnessMapUv),R.push(A.roughnessMapUv),R.push(A.anisotropyMapUv),R.push(A.clearcoatMapUv),R.push(A.clearcoatNormalMapUv),R.push(A.clearcoatRoughnessMapUv),R.push(A.iridescenceMapUv),R.push(A.iridescenceThicknessMapUv),R.push(A.sheenColorMapUv),R.push(A.sheenRoughnessMapUv),R.push(A.specularMapUv),R.push(A.specularColorMapUv),R.push(A.specularIntensityMapUv),R.push(A.transmissionMapUv),R.push(A.thicknessMapUv),R.push(A.combine),R.push(A.fogExp2),R.push(A.sizeAttenuation),R.push(A.morphTargetsCount),R.push(A.morphAttributeCount),R.push(A.numDirLights),R.push(A.numPointLights),R.push(A.numSpotLights),R.push(A.numSpotLightMaps),R.push(A.numHemiLights),R.push(A.numRectAreaLights),R.push(A.numDirLightShadows),R.push(A.numPointLightShadows),R.push(A.numSpotLightShadows),R.push(A.numSpotLightShadowsWithMaps),R.push(A.numLightProbes),R.push(A.shadowMapType),R.push(A.toneMapping),R.push(A.numClippingPlanes),R.push(A.numClipIntersection),R.push(A.depthPacking)}function E(R,A){l.disableAll(),A.supportsVertexTextures&&l.enable(0),A.instancing&&l.enable(1),A.instancingColor&&l.enable(2),A.instancingMorph&&l.enable(3),A.matcap&&l.enable(4),A.envMap&&l.enable(5),A.normalMapObjectSpace&&l.enable(6),A.normalMapTangentSpace&&l.enable(7),A.clearcoat&&l.enable(8),A.iridescence&&l.enable(9),A.alphaTest&&l.enable(10),A.vertexColors&&l.enable(11),A.vertexAlphas&&l.enable(12),A.vertexUv1s&&l.enable(13),A.vertexUv2s&&l.enable(14),A.vertexUv3s&&l.enable(15),A.vertexTangents&&l.enable(16),A.anisotropy&&l.enable(17),A.alphaHash&&l.enable(18),A.batching&&l.enable(19),A.dispersion&&l.enable(20),A.batchingColor&&l.enable(21),A.gradientMap&&l.enable(22),R.push(l.mask),l.disableAll(),A.fog&&l.enable(0),A.useFog&&l.enable(1),A.flatShading&&l.enable(2),A.logarithmicDepthBuffer&&l.enable(3),A.reversedDepthBuffer&&l.enable(4),A.skinning&&l.enable(5),A.morphTargets&&l.enable(6),A.morphNormals&&l.enable(7),A.morphColors&&l.enable(8),A.premultipliedAlpha&&l.enable(9),A.shadowMapEnabled&&l.enable(10),A.doubleSided&&l.enable(11),A.flipSided&&l.enable(12),A.useDepthPacking&&l.enable(13),A.dithering&&l.enable(14),A.transmission&&l.enable(15),A.sheen&&l.enable(16),A.opaque&&l.enable(17),A.pointsUvs&&l.enable(18),A.decodeVideoTexture&&l.enable(19),A.decodeVideoTextureEmissive&&l.enable(20),A.alphaToCoverage&&l.enable(21),R.push(l.mask)}function M(R){let A=x[R.type],B;if(A){let N=Ui[A];B=$p.clone(N.uniforms)}else B=R.uniforms;return B}function P(R,A){let B;for(let N=0,G=p.length;N<G;N++){let X=p[N];if(X.cacheKey===A){B=X,++B.usedTimes;break}}return B===void 0&&(B=new CM(i,A,R,o),p.push(B)),B}function C(R){if(--R.usedTimes===0){let A=p.indexOf(R);p[A]=p[p.length-1],p.pop(),R.destroy()}}function O(R){u.remove(R)}function F(){u.dispose()}return{getParameters:y,getProgramCacheKey:v,getUniforms:M,acquireProgram:P,releaseProgram:C,releaseShaderCache:O,programs:p,dispose:F}}function IM(){let i=new WeakMap;function e(c){return i.has(c)}function t(c){let l=i.get(c);return l===void 0&&(l={},i.set(c,l)),l}function n(c){i.delete(c)}function r(c,l,u){i.get(c)[l]=u}function o(){i=new WeakMap}return{has:e,get:t,remove:n,update:r,dispose:o}}function DM(i,e){return i.groupOrder!==e.groupOrder?i.groupOrder-e.groupOrder:i.renderOrder!==e.renderOrder?i.renderOrder-e.renderOrder:i.material.id!==e.material.id?i.material.id-e.material.id:i.z!==e.z?i.z-e.z:i.id-e.id}function mm(i,e){return i.groupOrder!==e.groupOrder?i.groupOrder-e.groupOrder:i.renderOrder!==e.renderOrder?i.renderOrder-e.renderOrder:i.z!==e.z?e.z-i.z:i.id-e.id}function gm(){let i=[],e=0,t=[],n=[],r=[];function o(){e=0,t.length=0,n.length=0,r.length=0}function c(d,m,g,x,b,y){let v=i[e];return v===void 0?(v={id:d.id,object:d,geometry:m,material:g,groupOrder:x,renderOrder:d.renderOrder,z:b,group:y},i[e]=v):(v.id=d.id,v.object=d,v.geometry=m,v.material=g,v.groupOrder=x,v.renderOrder=d.renderOrder,v.z=b,v.group=y),e++,v}function l(d,m,g,x,b,y){let v=c(d,m,g,x,b,y);g.transmission>0?n.push(v):g.transparent===!0?r.push(v):t.push(v)}function u(d,m,g,x,b,y){let v=c(d,m,g,x,b,y);g.transmission>0?n.unshift(v):g.transparent===!0?r.unshift(v):t.unshift(v)}function h(d,m){t.length>1&&t.sort(d||DM),n.length>1&&n.sort(m||mm),r.length>1&&r.sort(m||mm)}function p(){for(let d=e,m=i.length;d<m;d++){let g=i[d];if(g.id===null)break;g.id=null,g.object=null,g.geometry=null,g.material=null,g.group=null}}return{opaque:t,transmissive:n,transparent:r,init:o,push:l,unshift:u,finish:p,sort:h}}function FM(){let i=new WeakMap;function e(n,r){let o=i.get(n),c;return o===void 0?(c=new gm,i.set(n,[c])):r>=o.length?(c=new gm,o.push(c)):c=o[r],c}function t(){i=new WeakMap}return{get:e,dispose:t}}function LM(){let i={};return{get:function(e){if(i[e.id]!==void 0)return i[e.id];let t;switch(e.type){case"DirectionalLight":t={direction:new j,color:new Je};break;case"SpotLight":t={position:new j,direction:new j,color:new Je,distance:0,coneCos:0,penumbraCos:0,decay:0};break;case"PointLight":t={position:new j,color:new Je,distance:0,decay:0};break;case"HemisphereLight":t={direction:new j,skyColor:new Je,groundColor:new Je};break;case"RectAreaLight":t={color:new Je,position:new j,halfWidth:new j,halfHeight:new j};break}return i[e.id]=t,t}}}function UM(){let i={};return{get:function(e){if(i[e.id]!==void 0)return i[e.id];let t;switch(e.type){case"DirectionalLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new ft};break;case"SpotLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new ft};break;case"PointLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new ft,shadowCameraNear:1,shadowCameraFar:1e3};break}return i[e.id]=t,t}}}var NM=0;function OM(i,e){return(e.castShadow?2:0)-(i.castShadow?2:0)+(e.map?1:0)-(i.map?1:0)}function kM(i){let e=new LM,t=UM(),n={version:0,hash:{directionalLength:-1,pointLength:-1,spotLength:-1,rectAreaLength:-1,hemiLength:-1,numDirectionalShadows:-1,numPointShadows:-1,numSpotShadows:-1,numSpotMaps:-1,numLightProbes:-1},ambient:[0,0,0],probe:[],directional:[],directionalShadow:[],directionalShadowMap:[],directionalShadowMatrix:[],spot:[],spotLightMap:[],spotShadow:[],spotShadowMap:[],spotLightMatrix:[],rectArea:[],rectAreaLTC1:null,rectAreaLTC2:null,point:[],pointShadow:[],pointShadowMap:[],pointShadowMatrix:[],hemi:[],numSpotLightShadowsWithMaps:0,numLightProbes:0};for(let h=0;h<9;h++)n.probe.push(new j);let r=new j,o=new Dt,c=new Dt;function l(h){let p=0,d=0,m=0;for(let R=0;R<9;R++)n.probe[R].set(0,0,0);let g=0,x=0,b=0,y=0,v=0,T=0,E=0,M=0,P=0,C=0,O=0;h.sort(OM);for(let R=0,A=h.length;R<A;R++){let B=h[R],N=B.color,G=B.intensity,X=B.distance,Y=B.shadow&&B.shadow.map?B.shadow.map.texture:null;if(B.isAmbientLight)p+=N.r*G,d+=N.g*G,m+=N.b*G;else if(B.isLightProbe){for(let q=0;q<9;q++)n.probe[q].addScaledVector(B.sh.coefficients[q],G);O++}else if(B.isDirectionalLight){let q=e.get(B);if(q.color.copy(B.color).multiplyScalar(B.intensity),B.castShadow){let $=B.shadow,H=t.get(B);H.shadowIntensity=$.intensity,H.shadowBias=$.bias,H.shadowNormalBias=$.normalBias,H.shadowRadius=$.radius,H.shadowMapSize=$.mapSize,n.directionalShadow[g]=H,n.directionalShadowMap[g]=Y,n.directionalShadowMatrix[g]=B.shadow.matrix,T++}n.directional[g]=q,g++}else if(B.isSpotLight){let q=e.get(B);q.position.setFromMatrixPosition(B.matrixWorld),q.color.copy(N).multiplyScalar(G),q.distance=X,q.coneCos=Math.cos(B.angle),q.penumbraCos=Math.cos(B.angle*(1-B.penumbra)),q.decay=B.decay,n.spot[b]=q;let $=B.shadow;if(B.map&&(n.spotLightMap[P]=B.map,P++,$.updateMatrices(B),B.castShadow&&C++),n.spotLightMatrix[b]=$.matrix,B.castShadow){let H=t.get(B);H.shadowIntensity=$.intensity,H.shadowBias=$.bias,H.shadowNormalBias=$.normalBias,H.shadowRadius=$.radius,H.shadowMapSize=$.mapSize,n.spotShadow[b]=H,n.spotShadowMap[b]=Y,M++}b++}else if(B.isRectAreaLight){let q=e.get(B);q.color.copy(N).multiplyScalar(G),q.halfWidth.set(B.width*.5,0,0),q.halfHeight.set(0,B.height*.5,0),n.rectArea[y]=q,y++}else if(B.isPointLight){let q=e.get(B);if(q.color.copy(B.color).multiplyScalar(B.intensity),q.distance=B.distance,q.decay=B.decay,B.castShadow){let $=B.shadow,H=t.get(B);H.shadowIntensity=$.intensity,H.shadowBias=$.bias,H.shadowNormalBias=$.normalBias,H.shadowRadius=$.radius,H.shadowMapSize=$.mapSize,H.shadowCameraNear=$.camera.near,H.shadowCameraFar=$.camera.far,n.pointShadow[x]=H,n.pointShadowMap[x]=Y,n.pointShadowMatrix[x]=B.shadow.matrix,E++}n.point[x]=q,x++}else if(B.isHemisphereLight){let q=e.get(B);q.skyColor.copy(B.color).multiplyScalar(G),q.groundColor.copy(B.groundColor).multiplyScalar(G),n.hemi[v]=q,v++}}y>0&&(i.has("OES_texture_float_linear")===!0?(n.rectAreaLTC1=Le.LTC_FLOAT_1,n.rectAreaLTC2=Le.LTC_FLOAT_2):(n.rectAreaLTC1=Le.LTC_HALF_1,n.rectAreaLTC2=Le.LTC_HALF_2)),n.ambient[0]=p,n.ambient[1]=d,n.ambient[2]=m;let F=n.hash;(F.directionalLength!==g||F.pointLength!==x||F.spotLength!==b||F.rectAreaLength!==y||F.hemiLength!==v||F.numDirectionalShadows!==T||F.numPointShadows!==E||F.numSpotShadows!==M||F.numSpotMaps!==P||F.numLightProbes!==O)&&(n.directional.length=g,n.spot.length=b,n.rectArea.length=y,n.point.length=x,n.hemi.length=v,n.directionalShadow.length=T,n.directionalShadowMap.length=T,n.pointShadow.length=E,n.pointShadowMap.length=E,n.spotShadow.length=M,n.spotShadowMap.length=M,n.directionalShadowMatrix.length=T,n.pointShadowMatrix.length=E,n.spotLightMatrix.length=M+P-C,n.spotLightMap.length=P,n.numSpotLightShadowsWithMaps=C,n.numLightProbes=O,F.directionalLength=g,F.pointLength=x,F.spotLength=b,F.rectAreaLength=y,F.hemiLength=v,F.numDirectionalShadows=T,F.numPointShadows=E,F.numSpotShadows=M,F.numSpotMaps=P,F.numLightProbes=O,n.version=NM++)}function u(h,p){let d=0,m=0,g=0,x=0,b=0,y=p.matrixWorldInverse;for(let v=0,T=h.length;v<T;v++){let E=h[v];if(E.isDirectionalLight){let M=n.directional[d];M.direction.setFromMatrixPosition(E.matrixWorld),r.setFromMatrixPosition(E.target.matrixWorld),M.direction.sub(r),M.direction.transformDirection(y),d++}else if(E.isSpotLight){let M=n.spot[g];M.position.setFromMatrixPosition(E.matrixWorld),M.position.applyMatrix4(y),M.direction.setFromMatrixPosition(E.matrixWorld),r.setFromMatrixPosition(E.target.matrixWorld),M.direction.sub(r),M.direction.transformDirection(y),g++}else if(E.isRectAreaLight){let M=n.rectArea[x];M.position.setFromMatrixPosition(E.matrixWorld),M.position.applyMatrix4(y),c.identity(),o.copy(E.matrixWorld),o.premultiply(y),c.extractRotation(o),M.halfWidth.set(E.width*.5,0,0),M.halfHeight.set(0,E.height*.5,0),M.halfWidth.applyMatrix4(c),M.halfHeight.applyMatrix4(c),x++}else if(E.isPointLight){let M=n.point[m];M.position.setFromMatrixPosition(E.matrixWorld),M.position.applyMatrix4(y),m++}else if(E.isHemisphereLight){let M=n.hemi[b];M.direction.setFromMatrixPosition(E.matrixWorld),M.direction.transformDirection(y),b++}}}return{setup:l,setupView:u,state:n}}function _m(i){let e=new kM(i),t=[],n=[];function r(p){h.camera=p,t.length=0,n.length=0}function o(p){t.push(p)}function c(p){n.push(p)}function l(){e.setup(t)}function u(p){e.setupView(t,p)}let h={lightsArray:t,shadowsArray:n,camera:null,lights:e,transmissionRenderTarget:{}};return{init:r,state:h,setupLights:l,setupLightsView:u,pushLight:o,pushShadow:c}}function BM(i){let e=new WeakMap;function t(r,o=0){let c=e.get(r),l;return c===void 0?(l=new _m(i),e.set(r,[l])):o>=c.length?(l=new _m(i),c.push(l)):l=c[o],l}function n(){e=new WeakMap}return{get:t,dispose:n}}var zM=`void main() {
	gl_Position = vec4( position, 1.0 );
}`,VM=`uniform sampler2D shadow_pass;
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
}`;function HM(i,e,t){let n=new Ns,r=new ft,o=new ft,c=new Rt,l=new _c({depthPacking:Up}),u=new vc,h={},p=t.maxTextureSize,d={[ci]:cn,[cn]:ci,[bn]:bn},m=new hi({defines:{VSM_SAMPLES:8},uniforms:{shadow_pass:{value:null},resolution:{value:new ft},radius:{value:4}},vertexShader:zM,fragmentShader:VM}),g=m.clone();g.defines.HORIZONTAL_PASS=1;let x=new zt;x.setAttribute("position",new An(new Float32Array([-1,-1,.5,3,-1,.5,-1,3,.5]),3));let b=new kt(x,m),y=this;this.enabled=!1,this.autoUpdate=!0,this.needsUpdate=!1,this.type=fu;let v=this.type;this.render=function(C,O,F){if(y.enabled===!1||y.autoUpdate===!1&&y.needsUpdate===!1||C.length===0)return;let R=i.getRenderTarget(),A=i.getActiveCubeFace(),B=i.getActiveMipmapLevel(),N=i.state;N.setBlending(Qi),N.buffers.depth.getReversed()===!0?N.buffers.color.setClear(0,0,0,0):N.buffers.color.setClear(1,1,1,1),N.buffers.depth.setTest(!0),N.setScissorTest(!1);let G=v!==Fi&&this.type===Fi,X=v===Fi&&this.type!==Fi;for(let Y=0,q=C.length;Y<q;Y++){let $=C[Y],H=$.shadow;if(H===void 0){console.warn("THREE.WebGLShadowMap:",$,"has no shadow.");continue}if(H.autoUpdate===!1&&H.needsUpdate===!1)continue;r.copy(H.mapSize);let K=H.getFrameExtents();if(r.multiply(K),o.copy(H.mapSize),(r.x>p||r.y>p)&&(r.x>p&&(o.x=Math.floor(p/K.x),r.x=o.x*K.x,H.mapSize.x=o.x),r.y>p&&(o.y=Math.floor(p/K.y),r.y=o.y*K.y,H.mapSize.y=o.y)),H.map===null||G===!0||X===!0){let ge=this.type!==Fi?{minFilter:Cn,magFilter:Cn}:{};H.map!==null&&H.map.dispose(),H.map=new Pi(r.x,r.y,ge),H.map.texture.name=$.name+".shadowMap",H.camera.updateProjectionMatrix()}i.setRenderTarget(H.map),i.clear();let re=H.getViewportCount();for(let ge=0;ge<re;ge++){let Ne=H.getViewport(ge);c.set(o.x*Ne.x,o.y*Ne.y,o.x*Ne.z,o.y*Ne.w),N.viewport(c),H.updateMatrices($,ge),n=H.getFrustum(),M(O,F,H.camera,$,this.type)}H.isPointLightShadow!==!0&&this.type===Fi&&T(H,F),H.needsUpdate=!1}v=this.type,y.needsUpdate=!1,i.setRenderTarget(R,A,B)};function T(C,O){let F=e.update(b);m.defines.VSM_SAMPLES!==C.blurSamples&&(m.defines.VSM_SAMPLES=C.blurSamples,g.defines.VSM_SAMPLES=C.blurSamples,m.needsUpdate=!0,g.needsUpdate=!0),C.mapPass===null&&(C.mapPass=new Pi(r.x,r.y)),m.uniforms.shadow_pass.value=C.map.texture,m.uniforms.resolution.value=C.mapSize,m.uniforms.radius.value=C.radius,i.setRenderTarget(C.mapPass),i.clear(),i.renderBufferDirect(O,null,F,m,b,null),g.uniforms.shadow_pass.value=C.mapPass.texture,g.uniforms.resolution.value=C.mapSize,g.uniforms.radius.value=C.radius,i.setRenderTarget(C.map),i.clear(),i.renderBufferDirect(O,null,F,g,b,null)}function E(C,O,F,R){let A=null,B=F.isPointLight===!0?C.customDistanceMaterial:C.customDepthMaterial;if(B!==void 0)A=B;else if(A=F.isPointLight===!0?u:l,i.localClippingEnabled&&O.clipShadows===!0&&Array.isArray(O.clippingPlanes)&&O.clippingPlanes.length!==0||O.displacementMap&&O.displacementScale!==0||O.alphaMap&&O.alphaTest>0||O.map&&O.alphaTest>0||O.alphaToCoverage===!0){let N=A.uuid,G=O.uuid,X=h[N];X===void 0&&(X={},h[N]=X);let Y=X[G];Y===void 0&&(Y=A.clone(),X[G]=Y,O.addEventListener("dispose",P)),A=Y}if(A.visible=O.visible,A.wireframe=O.wireframe,R===Fi?A.side=O.shadowSide!==null?O.shadowSide:O.side:A.side=O.shadowSide!==null?O.shadowSide:d[O.side],A.alphaMap=O.alphaMap,A.alphaTest=O.alphaToCoverage===!0?.5:O.alphaTest,A.map=O.map,A.clipShadows=O.clipShadows,A.clippingPlanes=O.clippingPlanes,A.clipIntersection=O.clipIntersection,A.displacementMap=O.displacementMap,A.displacementScale=O.displacementScale,A.displacementBias=O.displacementBias,A.wireframeLinewidth=O.wireframeLinewidth,A.linewidth=O.linewidth,F.isPointLight===!0&&A.isMeshDistanceMaterial===!0){let N=i.properties.get(A);N.light=F}return A}function M(C,O,F,R,A){if(C.visible===!1)return;if(C.layers.test(O.layers)&&(C.isMesh||C.isLine||C.isPoints)&&(C.castShadow||C.receiveShadow&&A===Fi)&&(!C.frustumCulled||n.intersectsObject(C))){C.modelViewMatrix.multiplyMatrices(F.matrixWorldInverse,C.matrixWorld);let G=e.update(C),X=C.material;if(Array.isArray(X)){let Y=G.groups;for(let q=0,$=Y.length;q<$;q++){let H=Y[q],K=X[H.materialIndex];if(K&&K.visible){let re=E(C,K,R,A);C.onBeforeShadow(i,C,O,F,G,re,H),i.renderBufferDirect(F,null,G,re,C,H),C.onAfterShadow(i,C,O,F,G,re,H)}}}else if(X.visible){let Y=E(C,X,R,A);C.onBeforeShadow(i,C,O,F,G,Y,null),i.renderBufferDirect(F,null,G,Y,C,null),C.onAfterShadow(i,C,O,F,G,Y,null)}}let N=C.children;for(let G=0,X=N.length;G<X;G++)M(N[G],O,F,R,A)}function P(C){C.target.removeEventListener("dispose",P);for(let F in h){let R=h[F],A=C.target.uuid;A in R&&(R[A].dispose(),delete R[A])}}}var GM={[Pc]:Ic,[Dc]:Uc,[Fc]:Nc,[Hr]:Lc,[Ic]:Pc,[Uc]:Dc,[Nc]:Fc,[Lc]:Hr};function WM(i,e){function t(){let Z=!1,Ee=new Rt,Re=null,He=new Rt(0,0,0,0);return{setMask:function(Me){Re!==Me&&!Z&&(i.colorMask(Me,Me,Me,Me),Re=Me)},setLocked:function(Me){Z=Me},setClear:function(Me,_e,Ve,se,ue){ue===!0&&(Me*=se,_e*=se,Ve*=se),Ee.set(Me,_e,Ve,se),He.equals(Ee)===!1&&(i.clearColor(Me,_e,Ve,se),He.copy(Ee))},reset:function(){Z=!1,Re=null,He.set(-1,0,0,0)}}}function n(){let Z=!1,Ee=!1,Re=null,He=null,Me=null;return{setReversed:function(_e){if(Ee!==_e){let Ve=e.get("EXT_clip_control");_e?Ve.clipControlEXT(Ve.LOWER_LEFT_EXT,Ve.ZERO_TO_ONE_EXT):Ve.clipControlEXT(Ve.LOWER_LEFT_EXT,Ve.NEGATIVE_ONE_TO_ONE_EXT),Ee=_e;let se=Me;Me=null,this.setClear(se)}},getReversed:function(){return Ee},setTest:function(_e){_e?ce(i.DEPTH_TEST):be(i.DEPTH_TEST)},setMask:function(_e){Re!==_e&&!Z&&(i.depthMask(_e),Re=_e)},setFunc:function(_e){if(Ee&&(_e=GM[_e]),He!==_e){switch(_e){case Pc:i.depthFunc(i.NEVER);break;case Ic:i.depthFunc(i.ALWAYS);break;case Dc:i.depthFunc(i.LESS);break;case Hr:i.depthFunc(i.LEQUAL);break;case Fc:i.depthFunc(i.EQUAL);break;case Lc:i.depthFunc(i.GEQUAL);break;case Uc:i.depthFunc(i.GREATER);break;case Nc:i.depthFunc(i.NOTEQUAL);break;default:i.depthFunc(i.LEQUAL)}He=_e}},setLocked:function(_e){Z=_e},setClear:function(_e){Me!==_e&&(Ee&&(_e=1-_e),i.clearDepth(_e),Me=_e)},reset:function(){Z=!1,Re=null,He=null,Me=null,Ee=!1}}}function r(){let Z=!1,Ee=null,Re=null,He=null,Me=null,_e=null,Ve=null,se=null,ue=null;return{setTest:function(pt){Z||(pt?ce(i.STENCIL_TEST):be(i.STENCIL_TEST))},setMask:function(pt){Ee!==pt&&!Z&&(i.stencilMask(pt),Ee=pt)},setFunc:function(pt,Vn,Kt){(Re!==pt||He!==Vn||Me!==Kt)&&(i.stencilFunc(pt,Vn,Kt),Re=pt,He=Vn,Me=Kt)},setOp:function(pt,Vn,Kt){(_e!==pt||Ve!==Vn||se!==Kt)&&(i.stencilOp(pt,Vn,Kt),_e=pt,Ve=Vn,se=Kt)},setLocked:function(pt){Z=pt},setClear:function(pt){ue!==pt&&(i.clearStencil(pt),ue=pt)},reset:function(){Z=!1,Ee=null,Re=null,He=null,Me=null,_e=null,Ve=null,se=null,ue=null}}}let o=new t,c=new n,l=new r,u=new WeakMap,h=new WeakMap,p={},d={},m=new WeakMap,g=[],x=null,b=!1,y=null,v=null,T=null,E=null,M=null,P=null,C=null,O=new Je(0,0,0),F=0,R=!1,A=null,B=null,N=null,G=null,X=null,Y=i.getParameter(i.MAX_COMBINED_TEXTURE_IMAGE_UNITS),q=!1,$=0,H=i.getParameter(i.VERSION);H.indexOf("WebGL")!==-1?($=parseFloat(/^WebGL (\d)/.exec(H)[1]),q=$>=1):H.indexOf("OpenGL ES")!==-1&&($=parseFloat(/^OpenGL ES (\d)/.exec(H)[1]),q=$>=2);let K=null,re={},ge=i.getParameter(i.SCISSOR_BOX),Ne=i.getParameter(i.VIEWPORT),qe=new Rt().fromArray(ge),ot=new Rt().fromArray(Ne);function et(Z,Ee,Re,He){let Me=new Uint8Array(4),_e=i.createTexture();i.bindTexture(Z,_e),i.texParameteri(Z,i.TEXTURE_MIN_FILTER,i.NEAREST),i.texParameteri(Z,i.TEXTURE_MAG_FILTER,i.NEAREST);for(let Ve=0;Ve<Re;Ve++)Z===i.TEXTURE_3D||Z===i.TEXTURE_2D_ARRAY?i.texImage3D(Ee,0,i.RGBA,1,1,He,0,i.RGBA,i.UNSIGNED_BYTE,Me):i.texImage2D(Ee+Ve,0,i.RGBA,1,1,0,i.RGBA,i.UNSIGNED_BYTE,Me);return _e}let he={};he[i.TEXTURE_2D]=et(i.TEXTURE_2D,i.TEXTURE_2D,1),he[i.TEXTURE_CUBE_MAP]=et(i.TEXTURE_CUBE_MAP,i.TEXTURE_CUBE_MAP_POSITIVE_X,6),he[i.TEXTURE_2D_ARRAY]=et(i.TEXTURE_2D_ARRAY,i.TEXTURE_2D_ARRAY,1,1),he[i.TEXTURE_3D]=et(i.TEXTURE_3D,i.TEXTURE_3D,1,1),o.setClear(0,0,0,1),c.setClear(1),l.setClear(0),ce(i.DEPTH_TEST),c.setFunc(Hr),je(!1),ze(uu),ce(i.CULL_FACE),at(Qi);function ce(Z){p[Z]!==!0&&(i.enable(Z),p[Z]=!0)}function be(Z){p[Z]!==!1&&(i.disable(Z),p[Z]=!1)}function De(Z,Ee){return d[Z]!==Ee?(i.bindFramebuffer(Z,Ee),d[Z]=Ee,Z===i.DRAW_FRAMEBUFFER&&(d[i.FRAMEBUFFER]=Ee),Z===i.FRAMEBUFFER&&(d[i.DRAW_FRAMEBUFFER]=Ee),!0):!1}function Ce(Z,Ee){let Re=g,He=!1;if(Z){Re=m.get(Ee),Re===void 0&&(Re=[],m.set(Ee,Re));let Me=Z.textures;if(Re.length!==Me.length||Re[0]!==i.COLOR_ATTACHMENT0){for(let _e=0,Ve=Me.length;_e<Ve;_e++)Re[_e]=i.COLOR_ATTACHMENT0+_e;Re.length=Me.length,He=!0}}else Re[0]!==i.BACK&&(Re[0]=i.BACK,He=!0);He&&i.drawBuffers(Re)}function me(Z){return x!==Z?(i.useProgram(Z),x=Z,!0):!1}let Pe={[gr]:i.FUNC_ADD,[ap]:i.FUNC_SUBTRACT,[cp]:i.FUNC_REVERSE_SUBTRACT};Pe[lp]=i.MIN,Pe[hp]=i.MAX;let W={[up]:i.ZERO,[fp]:i.ONE,[dp]:i.SRC_COLOR,[oc]:i.SRC_ALPHA,[yp]:i.SRC_ALPHA_SATURATE,[_p]:i.DST_COLOR,[mp]:i.DST_ALPHA,[pp]:i.ONE_MINUS_SRC_COLOR,[ac]:i.ONE_MINUS_SRC_ALPHA,[vp]:i.ONE_MINUS_DST_COLOR,[gp]:i.ONE_MINUS_DST_ALPHA,[xp]:i.CONSTANT_COLOR,[Sp]:i.ONE_MINUS_CONSTANT_COLOR,[bp]:i.CONSTANT_ALPHA,[Mp]:i.ONE_MINUS_CONSTANT_ALPHA};function at(Z,Ee,Re,He,Me,_e,Ve,se,ue,pt){if(Z===Qi){b===!0&&(be(i.BLEND),b=!1);return}if(b===!1&&(ce(i.BLEND),b=!0),Z!==op){if(Z!==y||pt!==R){if((v!==gr||M!==gr)&&(i.blendEquation(i.FUNC_ADD),v=gr,M=gr),pt)switch(Z){case Vr:i.blendFuncSeparate(i.ONE,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case du:i.blendFunc(i.ONE,i.ONE);break;case pu:i.blendFuncSeparate(i.ZERO,i.ONE_MINUS_SRC_COLOR,i.ZERO,i.ONE);break;case mu:i.blendFuncSeparate(i.DST_COLOR,i.ONE_MINUS_SRC_ALPHA,i.ZERO,i.ONE);break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}else switch(Z){case Vr:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case du:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE,i.ONE,i.ONE);break;case pu:console.error("THREE.WebGLState: SubtractiveBlending requires material.premultipliedAlpha = true");break;case mu:console.error("THREE.WebGLState: MultiplyBlending requires material.premultipliedAlpha = true");break;default:console.error("THREE.WebGLState: Invalid blending: ",Z);break}T=null,E=null,P=null,C=null,O.set(0,0,0),F=0,y=Z,R=pt}return}Me=Me||Ee,_e=_e||Re,Ve=Ve||He,(Ee!==v||Me!==M)&&(i.blendEquationSeparate(Pe[Ee],Pe[Me]),v=Ee,M=Me),(Re!==T||He!==E||_e!==P||Ve!==C)&&(i.blendFuncSeparate(W[Re],W[He],W[_e],W[Ve]),T=Re,E=He,P=_e,C=Ve),(se.equals(O)===!1||ue!==F)&&(i.blendColor(se.r,se.g,se.b,ue),O.copy(se),F=ue),y=Z,R=!1}function Ge(Z,Ee){Z.side===bn?be(i.CULL_FACE):ce(i.CULL_FACE);let Re=Z.side===cn;Ee&&(Re=!Re),je(Re),Z.blending===Vr&&Z.transparent===!1?at(Qi):at(Z.blending,Z.blendEquation,Z.blendSrc,Z.blendDst,Z.blendEquationAlpha,Z.blendSrcAlpha,Z.blendDstAlpha,Z.blendColor,Z.blendAlpha,Z.premultipliedAlpha),c.setFunc(Z.depthFunc),c.setTest(Z.depthTest),c.setMask(Z.depthWrite),o.setMask(Z.colorWrite);let He=Z.stencilWrite;l.setTest(He),He&&(l.setMask(Z.stencilWriteMask),l.setFunc(Z.stencilFunc,Z.stencilRef,Z.stencilFuncMask),l.setOp(Z.stencilFail,Z.stencilZFail,Z.stencilZPass)),Be(Z.polygonOffset,Z.polygonOffsetFactor,Z.polygonOffsetUnits),Z.alphaToCoverage===!0?ce(i.SAMPLE_ALPHA_TO_COVERAGE):be(i.SAMPLE_ALPHA_TO_COVERAGE)}function je(Z){A!==Z&&(Z?i.frontFace(i.CW):i.frontFace(i.CCW),A=Z)}function ze(Z){Z!==ip?(ce(i.CULL_FACE),Z!==B&&(Z===uu?i.cullFace(i.BACK):Z===rp?i.cullFace(i.FRONT):i.cullFace(i.FRONT_AND_BACK))):be(i.CULL_FACE),B=Z}function At(Z){Z!==N&&(q&&i.lineWidth(Z),N=Z)}function Be(Z,Ee,Re){Z?(ce(i.POLYGON_OFFSET_FILL),(G!==Ee||X!==Re)&&(i.polygonOffset(Ee,Re),G=Ee,X=Re)):be(i.POLYGON_OFFSET_FILL)}function ht(Z){Z?ce(i.SCISSOR_TEST):be(i.SCISSOR_TEST)}function Vt(Z){Z===void 0&&(Z=i.TEXTURE0+Y-1),K!==Z&&(i.activeTexture(Z),K=Z)}function Ct(Z,Ee,Re){Re===void 0&&(K===null?Re=i.TEXTURE0+Y-1:Re=K);let He=re[Re];He===void 0&&(He={type:void 0,texture:void 0},re[Re]=He),(He.type!==Z||He.texture!==Ee)&&(K!==Re&&(i.activeTexture(Re),K=Re),i.bindTexture(Z,Ee||he[Z]),He.type=Z,He.texture=Ee)}function V(){let Z=re[K];Z!==void 0&&Z.type!==void 0&&(i.bindTexture(Z.type,null),Z.type=void 0,Z.texture=void 0)}function U(){try{i.compressedTexImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function ie(){try{i.compressedTexImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function pe(){try{i.texSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function ye(){try{i.texSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function oe(){try{i.compressedTexSubImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function ke(){try{i.compressedTexSubImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Ae(){try{i.texStorage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function $e(){try{i.texStorage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Ye(){try{i.texImage2D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Te(){try{i.texImage3D(...arguments)}catch(Z){console.error("THREE.WebGLState:",Z)}}function Ue(Z){qe.equals(Z)===!1&&(i.scissor(Z.x,Z.y,Z.z,Z.w),qe.copy(Z))}function rt(Z){ot.equals(Z)===!1&&(i.viewport(Z.x,Z.y,Z.z,Z.w),ot.copy(Z))}function Ze(Z,Ee){let Re=h.get(Ee);Re===void 0&&(Re=new WeakMap,h.set(Ee,Re));let He=Re.get(Z);He===void 0&&(He=i.getUniformBlockIndex(Ee,Z.name),Re.set(Z,He))}function Fe(Z,Ee){let He=h.get(Ee).get(Z);u.get(Ee)!==He&&(i.uniformBlockBinding(Ee,He,Z.__bindingPointIndex),u.set(Ee,He))}function ct(){i.disable(i.BLEND),i.disable(i.CULL_FACE),i.disable(i.DEPTH_TEST),i.disable(i.POLYGON_OFFSET_FILL),i.disable(i.SCISSOR_TEST),i.disable(i.STENCIL_TEST),i.disable(i.SAMPLE_ALPHA_TO_COVERAGE),i.blendEquation(i.FUNC_ADD),i.blendFunc(i.ONE,i.ZERO),i.blendFuncSeparate(i.ONE,i.ZERO,i.ONE,i.ZERO),i.blendColor(0,0,0,0),i.colorMask(!0,!0,!0,!0),i.clearColor(0,0,0,0),i.depthMask(!0),i.depthFunc(i.LESS),c.setReversed(!1),i.clearDepth(1),i.stencilMask(4294967295),i.stencilFunc(i.ALWAYS,0,4294967295),i.stencilOp(i.KEEP,i.KEEP,i.KEEP),i.clearStencil(0),i.cullFace(i.BACK),i.frontFace(i.CCW),i.polygonOffset(0,0),i.activeTexture(i.TEXTURE0),i.bindFramebuffer(i.FRAMEBUFFER,null),i.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),i.bindFramebuffer(i.READ_FRAMEBUFFER,null),i.useProgram(null),i.lineWidth(1),i.scissor(0,0,i.canvas.width,i.canvas.height),i.viewport(0,0,i.canvas.width,i.canvas.height),p={},K=null,re={},d={},m=new WeakMap,g=[],x=null,b=!1,y=null,v=null,T=null,E=null,M=null,P=null,C=null,O=new Je(0,0,0),F=0,R=!1,A=null,B=null,N=null,G=null,X=null,qe.set(0,0,i.canvas.width,i.canvas.height),ot.set(0,0,i.canvas.width,i.canvas.height),o.reset(),c.reset(),l.reset()}return{buffers:{color:o,depth:c,stencil:l},enable:ce,disable:be,bindFramebuffer:De,drawBuffers:Ce,useProgram:me,setBlending:at,setMaterial:Ge,setFlipSided:je,setCullFace:ze,setLineWidth:At,setPolygonOffset:Be,setScissorTest:ht,activeTexture:Vt,bindTexture:Ct,unbindTexture:V,compressedTexImage2D:U,compressedTexImage3D:ie,texImage2D:Ye,texImage3D:Te,updateUBOMapping:Ze,uniformBlockBinding:Fe,texStorage2D:Ae,texStorage3D:$e,texSubImage2D:pe,texSubImage3D:ye,compressedTexSubImage2D:oe,compressedTexSubImage3D:ke,scissor:Ue,viewport:rt,reset:ct}}function XM(i,e,t,n,r,o,c){let l=e.has("WEBGL_multisampled_render_to_texture")?e.get("WEBGL_multisampled_render_to_texture"):null,u=typeof navigator>"u"?!1:/OculusBrowser/g.test(navigator.userAgent),h=new ft,p=new WeakMap,d,m=new WeakMap,g=!1;try{g=typeof OffscreenCanvas<"u"&&new OffscreenCanvas(1,1).getContext("2d")!==null}catch{}function x(V,U){return g?new OffscreenCanvas(V,U):Mo("canvas")}function b(V,U,ie){let pe=1,ye=Ct(V);if((ye.width>ie||ye.height>ie)&&(pe=ie/Math.max(ye.width,ye.height)),pe<1)if(typeof HTMLImageElement<"u"&&V instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&V instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&V instanceof ImageBitmap||typeof VideoFrame<"u"&&V instanceof VideoFrame){let oe=Math.floor(pe*ye.width),ke=Math.floor(pe*ye.height);d===void 0&&(d=x(oe,ke));let Ae=U?x(oe,ke):d;return Ae.width=oe,Ae.height=ke,Ae.getContext("2d").drawImage(V,0,0,oe,ke),console.warn("THREE.WebGLRenderer: Texture has been resized from ("+ye.width+"x"+ye.height+") to ("+oe+"x"+ke+")."),Ae}else return"data"in V&&console.warn("THREE.WebGLRenderer: Image in DataTexture is too big ("+ye.width+"x"+ye.height+")."),V;return V}function y(V){return V.generateMipmaps}function v(V){i.generateMipmap(V)}function T(V){return V.isWebGLCubeRenderTarget?i.TEXTURE_CUBE_MAP:V.isWebGL3DRenderTarget?i.TEXTURE_3D:V.isWebGLArrayRenderTarget||V.isCompressedArrayTexture?i.TEXTURE_2D_ARRAY:i.TEXTURE_2D}function E(V,U,ie,pe,ye=!1){if(V!==null){if(i[V]!==void 0)return i[V];console.warn("THREE.WebGLRenderer: Attempt to use non-existing WebGL internal format '"+V+"'")}let oe=U;if(U===i.RED&&(ie===i.FLOAT&&(oe=i.R32F),ie===i.HALF_FLOAT&&(oe=i.R16F),ie===i.UNSIGNED_BYTE&&(oe=i.R8)),U===i.RED_INTEGER&&(ie===i.UNSIGNED_BYTE&&(oe=i.R8UI),ie===i.UNSIGNED_SHORT&&(oe=i.R16UI),ie===i.UNSIGNED_INT&&(oe=i.R32UI),ie===i.BYTE&&(oe=i.R8I),ie===i.SHORT&&(oe=i.R16I),ie===i.INT&&(oe=i.R32I)),U===i.RG&&(ie===i.FLOAT&&(oe=i.RG32F),ie===i.HALF_FLOAT&&(oe=i.RG16F),ie===i.UNSIGNED_BYTE&&(oe=i.RG8)),U===i.RG_INTEGER&&(ie===i.UNSIGNED_BYTE&&(oe=i.RG8UI),ie===i.UNSIGNED_SHORT&&(oe=i.RG16UI),ie===i.UNSIGNED_INT&&(oe=i.RG32UI),ie===i.BYTE&&(oe=i.RG8I),ie===i.SHORT&&(oe=i.RG16I),ie===i.INT&&(oe=i.RG32I)),U===i.RGB_INTEGER&&(ie===i.UNSIGNED_BYTE&&(oe=i.RGB8UI),ie===i.UNSIGNED_SHORT&&(oe=i.RGB16UI),ie===i.UNSIGNED_INT&&(oe=i.RGB32UI),ie===i.BYTE&&(oe=i.RGB8I),ie===i.SHORT&&(oe=i.RGB16I),ie===i.INT&&(oe=i.RGB32I)),U===i.RGBA_INTEGER&&(ie===i.UNSIGNED_BYTE&&(oe=i.RGBA8UI),ie===i.UNSIGNED_SHORT&&(oe=i.RGBA16UI),ie===i.UNSIGNED_INT&&(oe=i.RGBA32UI),ie===i.BYTE&&(oe=i.RGBA8I),ie===i.SHORT&&(oe=i.RGBA16I),ie===i.INT&&(oe=i.RGBA32I)),U===i.RGB&&(ie===i.UNSIGNED_INT_5_9_9_9_REV&&(oe=i.RGB9_E5),ie===i.UNSIGNED_INT_10F_11F_11F_REV&&(oe=i.R11F_G11F_B10F)),U===i.RGBA){let ke=ye?So:bt.getTransfer(pe);ie===i.FLOAT&&(oe=i.RGBA32F),ie===i.HALF_FLOAT&&(oe=i.RGBA16F),ie===i.UNSIGNED_BYTE&&(oe=ke===Pt?i.SRGB8_ALPHA8:i.RGBA8),ie===i.UNSIGNED_SHORT_4_4_4_4&&(oe=i.RGBA4),ie===i.UNSIGNED_SHORT_5_5_5_1&&(oe=i.RGB5_A1)}return(oe===i.R16F||oe===i.R32F||oe===i.RG16F||oe===i.RG32F||oe===i.RGBA16F||oe===i.RGBA32F)&&e.get("EXT_color_buffer_float"),oe}function M(V,U){let ie;return V?U===null||U===Sr||U===zs?ie=i.DEPTH24_STENCIL8:U===di?ie=i.DEPTH32F_STENCIL8:U===ks&&(ie=i.DEPTH24_STENCIL8,console.warn("DepthTexture: 16 bit depth attachment is not supported with stencil. Using 24-bit attachment.")):U===null||U===Sr||U===zs?ie=i.DEPTH_COMPONENT24:U===di?ie=i.DEPTH_COMPONENT32F:U===ks&&(ie=i.DEPTH_COMPONENT16),ie}function P(V,U){return y(V)===!0||V.isFramebufferTexture&&V.minFilter!==Cn&&V.minFilter!==Bn?Math.log2(Math.max(U.width,U.height))+1:V.mipmaps!==void 0&&V.mipmaps.length>0?V.mipmaps.length:V.isCompressedTexture&&Array.isArray(V.image)?U.mipmaps.length:1}function C(V){let U=V.target;U.removeEventListener("dispose",C),F(U),U.isVideoTexture&&p.delete(U)}function O(V){let U=V.target;U.removeEventListener("dispose",O),A(U)}function F(V){let U=n.get(V);if(U.__webglInit===void 0)return;let ie=V.source,pe=m.get(ie);if(pe){let ye=pe[U.__cacheKey];ye.usedTimes--,ye.usedTimes===0&&R(V),Object.keys(pe).length===0&&m.delete(ie)}n.remove(V)}function R(V){let U=n.get(V);i.deleteTexture(U.__webglTexture);let ie=V.source,pe=m.get(ie);delete pe[U.__cacheKey],c.memory.textures--}function A(V){let U=n.get(V);if(V.depthTexture&&(V.depthTexture.dispose(),n.remove(V.depthTexture)),V.isWebGLCubeRenderTarget)for(let pe=0;pe<6;pe++){if(Array.isArray(U.__webglFramebuffer[pe]))for(let ye=0;ye<U.__webglFramebuffer[pe].length;ye++)i.deleteFramebuffer(U.__webglFramebuffer[pe][ye]);else i.deleteFramebuffer(U.__webglFramebuffer[pe]);U.__webglDepthbuffer&&i.deleteRenderbuffer(U.__webglDepthbuffer[pe])}else{if(Array.isArray(U.__webglFramebuffer))for(let pe=0;pe<U.__webglFramebuffer.length;pe++)i.deleteFramebuffer(U.__webglFramebuffer[pe]);else i.deleteFramebuffer(U.__webglFramebuffer);if(U.__webglDepthbuffer&&i.deleteRenderbuffer(U.__webglDepthbuffer),U.__webglMultisampledFramebuffer&&i.deleteFramebuffer(U.__webglMultisampledFramebuffer),U.__webglColorRenderbuffer)for(let pe=0;pe<U.__webglColorRenderbuffer.length;pe++)U.__webglColorRenderbuffer[pe]&&i.deleteRenderbuffer(U.__webglColorRenderbuffer[pe]);U.__webglDepthRenderbuffer&&i.deleteRenderbuffer(U.__webglDepthRenderbuffer)}let ie=V.textures;for(let pe=0,ye=ie.length;pe<ye;pe++){let oe=n.get(ie[pe]);oe.__webglTexture&&(i.deleteTexture(oe.__webglTexture),c.memory.textures--),n.remove(ie[pe])}n.remove(V)}let B=0;function N(){B=0}function G(){let V=B;return V>=r.maxTextures&&console.warn("THREE.WebGLTextures: Trying to use "+V+" texture units while this GPU supports only "+r.maxTextures),B+=1,V}function X(V){let U=[];return U.push(V.wrapS),U.push(V.wrapT),U.push(V.wrapR||0),U.push(V.magFilter),U.push(V.minFilter),U.push(V.anisotropy),U.push(V.internalFormat),U.push(V.format),U.push(V.type),U.push(V.generateMipmaps),U.push(V.premultiplyAlpha),U.push(V.flipY),U.push(V.unpackAlignment),U.push(V.colorSpace),U.join()}function Y(V,U){let ie=n.get(V);if(V.isVideoTexture&&ht(V),V.isRenderTargetTexture===!1&&V.isExternalTexture!==!0&&V.version>0&&ie.__version!==V.version){let pe=V.image;if(pe===null)console.warn("THREE.WebGLRenderer: Texture marked for update but no image data found.");else if(pe.complete===!1)console.warn("THREE.WebGLRenderer: Texture marked for update but image is incomplete");else{he(ie,V,U);return}}else V.isExternalTexture&&(ie.__webglTexture=V.sourceTexture?V.sourceTexture:null);t.bindTexture(i.TEXTURE_2D,ie.__webglTexture,i.TEXTURE0+U)}function q(V,U){let ie=n.get(V);if(V.isRenderTargetTexture===!1&&V.version>0&&ie.__version!==V.version){he(ie,V,U);return}t.bindTexture(i.TEXTURE_2D_ARRAY,ie.__webglTexture,i.TEXTURE0+U)}function $(V,U){let ie=n.get(V);if(V.isRenderTargetTexture===!1&&V.version>0&&ie.__version!==V.version){he(ie,V,U);return}t.bindTexture(i.TEXTURE_3D,ie.__webglTexture,i.TEXTURE0+U)}function H(V,U){let ie=n.get(V);if(V.version>0&&ie.__version!==V.version){ce(ie,V,U);return}t.bindTexture(i.TEXTURE_CUBE_MAP,ie.__webglTexture,i.TEXTURE0+U)}let K={[Ps]:i.REPEAT,[mr]:i.CLAMP_TO_EDGE,[cc]:i.MIRRORED_REPEAT},re={[Cn]:i.NEAREST,[Fp]:i.NEAREST_MIPMAP_NEAREST,[$o]:i.NEAREST_MIPMAP_LINEAR,[Bn]:i.LINEAR,[zc]:i.LINEAR_MIPMAP_NEAREST,[Li]:i.LINEAR_MIPMAP_LINEAR},ge={[Op]:i.NEVER,[Gp]:i.ALWAYS,[kp]:i.LESS,[wu]:i.LEQUAL,[Bp]:i.EQUAL,[Hp]:i.GEQUAL,[zp]:i.GREATER,[Vp]:i.NOTEQUAL};function Ne(V,U){if(U.type===di&&e.has("OES_texture_float_linear")===!1&&(U.magFilter===Bn||U.magFilter===zc||U.magFilter===$o||U.magFilter===Li||U.minFilter===Bn||U.minFilter===zc||U.minFilter===$o||U.minFilter===Li)&&console.warn("THREE.WebGLRenderer: Unable to use linear filtering with floating point textures. OES_texture_float_linear not supported on this device."),i.texParameteri(V,i.TEXTURE_WRAP_S,K[U.wrapS]),i.texParameteri(V,i.TEXTURE_WRAP_T,K[U.wrapT]),(V===i.TEXTURE_3D||V===i.TEXTURE_2D_ARRAY)&&i.texParameteri(V,i.TEXTURE_WRAP_R,K[U.wrapR]),i.texParameteri(V,i.TEXTURE_MAG_FILTER,re[U.magFilter]),i.texParameteri(V,i.TEXTURE_MIN_FILTER,re[U.minFilter]),U.compareFunction&&(i.texParameteri(V,i.TEXTURE_COMPARE_MODE,i.COMPARE_REF_TO_TEXTURE),i.texParameteri(V,i.TEXTURE_COMPARE_FUNC,ge[U.compareFunction])),e.has("EXT_texture_filter_anisotropic")===!0){if(U.magFilter===Cn||U.minFilter!==$o&&U.minFilter!==Li||U.type===di&&e.has("OES_texture_float_linear")===!1)return;if(U.anisotropy>1||n.get(U).__currentAnisotropy){let ie=e.get("EXT_texture_filter_anisotropic");i.texParameterf(V,ie.TEXTURE_MAX_ANISOTROPY_EXT,Math.min(U.anisotropy,r.getMaxAnisotropy())),n.get(U).__currentAnisotropy=U.anisotropy}}}function qe(V,U){let ie=!1;V.__webglInit===void 0&&(V.__webglInit=!0,U.addEventListener("dispose",C));let pe=U.source,ye=m.get(pe);ye===void 0&&(ye={},m.set(pe,ye));let oe=X(U);if(oe!==V.__cacheKey){ye[oe]===void 0&&(ye[oe]={texture:i.createTexture(),usedTimes:0},c.memory.textures++,ie=!0),ye[oe].usedTimes++;let ke=ye[V.__cacheKey];ke!==void 0&&(ye[V.__cacheKey].usedTimes--,ke.usedTimes===0&&R(U)),V.__cacheKey=oe,V.__webglTexture=ye[oe].texture}return ie}function ot(V,U,ie){return Math.floor(Math.floor(V/ie)/U)}function et(V,U,ie,pe){let oe=V.updateRanges;if(oe.length===0)t.texSubImage2D(i.TEXTURE_2D,0,0,0,U.width,U.height,ie,pe,U.data);else{oe.sort((Te,Ue)=>Te.start-Ue.start);let ke=0;for(let Te=1;Te<oe.length;Te++){let Ue=oe[ke],rt=oe[Te],Ze=Ue.start+Ue.count,Fe=ot(rt.start,U.width,4),ct=ot(Ue.start,U.width,4);rt.start<=Ze+1&&Fe===ct&&ot(rt.start+rt.count-1,U.width,4)===Fe?Ue.count=Math.max(Ue.count,rt.start+rt.count-Ue.start):(++ke,oe[ke]=rt)}oe.length=ke+1;let Ae=i.getParameter(i.UNPACK_ROW_LENGTH),$e=i.getParameter(i.UNPACK_SKIP_PIXELS),Ye=i.getParameter(i.UNPACK_SKIP_ROWS);i.pixelStorei(i.UNPACK_ROW_LENGTH,U.width);for(let Te=0,Ue=oe.length;Te<Ue;Te++){let rt=oe[Te],Ze=Math.floor(rt.start/4),Fe=Math.ceil(rt.count/4),ct=Ze%U.width,Z=Math.floor(Ze/U.width),Ee=Fe,Re=1;i.pixelStorei(i.UNPACK_SKIP_PIXELS,ct),i.pixelStorei(i.UNPACK_SKIP_ROWS,Z),t.texSubImage2D(i.TEXTURE_2D,0,ct,Z,Ee,Re,ie,pe,U.data)}V.clearUpdateRanges(),i.pixelStorei(i.UNPACK_ROW_LENGTH,Ae),i.pixelStorei(i.UNPACK_SKIP_PIXELS,$e),i.pixelStorei(i.UNPACK_SKIP_ROWS,Ye)}}function he(V,U,ie){let pe=i.TEXTURE_2D;(U.isDataArrayTexture||U.isCompressedArrayTexture)&&(pe=i.TEXTURE_2D_ARRAY),U.isData3DTexture&&(pe=i.TEXTURE_3D);let ye=qe(V,U),oe=U.source;t.bindTexture(pe,V.__webglTexture,i.TEXTURE0+ie);let ke=n.get(oe);if(oe.version!==ke.__version||ye===!0){t.activeTexture(i.TEXTURE0+ie);let Ae=bt.getPrimaries(bt.workingColorSpace),$e=U.colorSpace===tr?null:bt.getPrimaries(U.colorSpace),Ye=U.colorSpace===tr||Ae===$e?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,U.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,U.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,U.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,Ye);let Te=b(U.image,!1,r.maxTextureSize);Te=Vt(U,Te);let Ue=o.convert(U.format,U.colorSpace),rt=o.convert(U.type),Ze=E(U.internalFormat,Ue,rt,U.colorSpace,U.isVideoTexture);Ne(pe,U);let Fe,ct=U.mipmaps,Z=U.isVideoTexture!==!0,Ee=ke.__version===void 0||ye===!0,Re=oe.dataReady,He=P(U,Te);if(U.isDepthTexture)Ze=M(U.format===Vs,U.type),Ee&&(Z?t.texStorage2D(i.TEXTURE_2D,1,Ze,Te.width,Te.height):t.texImage2D(i.TEXTURE_2D,0,Ze,Te.width,Te.height,0,Ue,rt,null));else if(U.isDataTexture)if(ct.length>0){Z&&Ee&&t.texStorage2D(i.TEXTURE_2D,He,Ze,ct[0].width,ct[0].height);for(let Me=0,_e=ct.length;Me<_e;Me++)Fe=ct[Me],Z?Re&&t.texSubImage2D(i.TEXTURE_2D,Me,0,0,Fe.width,Fe.height,Ue,rt,Fe.data):t.texImage2D(i.TEXTURE_2D,Me,Ze,Fe.width,Fe.height,0,Ue,rt,Fe.data);U.generateMipmaps=!1}else Z?(Ee&&t.texStorage2D(i.TEXTURE_2D,He,Ze,Te.width,Te.height),Re&&et(U,Te,Ue,rt)):t.texImage2D(i.TEXTURE_2D,0,Ze,Te.width,Te.height,0,Ue,rt,Te.data);else if(U.isCompressedTexture)if(U.isCompressedArrayTexture){Z&&Ee&&t.texStorage3D(i.TEXTURE_2D_ARRAY,He,Ze,ct[0].width,ct[0].height,Te.depth);for(let Me=0,_e=ct.length;Me<_e;Me++)if(Fe=ct[Me],U.format!==Rn)if(Ue!==null)if(Z){if(Re)if(U.layerUpdates.size>0){let Ve=Pu(Fe.width,Fe.height,U.format,U.type);for(let se of U.layerUpdates){let ue=Fe.data.subarray(se*Ve/Fe.data.BYTES_PER_ELEMENT,(se+1)*Ve/Fe.data.BYTES_PER_ELEMENT);t.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,Me,0,0,se,Fe.width,Fe.height,1,Ue,ue)}U.clearLayerUpdates()}else t.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,Me,0,0,0,Fe.width,Fe.height,Te.depth,Ue,Fe.data)}else t.compressedTexImage3D(i.TEXTURE_2D_ARRAY,Me,Ze,Fe.width,Fe.height,Te.depth,0,Fe.data,0,0);else console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()");else Z?Re&&t.texSubImage3D(i.TEXTURE_2D_ARRAY,Me,0,0,0,Fe.width,Fe.height,Te.depth,Ue,rt,Fe.data):t.texImage3D(i.TEXTURE_2D_ARRAY,Me,Ze,Fe.width,Fe.height,Te.depth,0,Ue,rt,Fe.data)}else{Z&&Ee&&t.texStorage2D(i.TEXTURE_2D,He,Ze,ct[0].width,ct[0].height);for(let Me=0,_e=ct.length;Me<_e;Me++)Fe=ct[Me],U.format!==Rn?Ue!==null?Z?Re&&t.compressedTexSubImage2D(i.TEXTURE_2D,Me,0,0,Fe.width,Fe.height,Ue,Fe.data):t.compressedTexImage2D(i.TEXTURE_2D,Me,Ze,Fe.width,Fe.height,0,Fe.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()"):Z?Re&&t.texSubImage2D(i.TEXTURE_2D,Me,0,0,Fe.width,Fe.height,Ue,rt,Fe.data):t.texImage2D(i.TEXTURE_2D,Me,Ze,Fe.width,Fe.height,0,Ue,rt,Fe.data)}else if(U.isDataArrayTexture)if(Z){if(Ee&&t.texStorage3D(i.TEXTURE_2D_ARRAY,He,Ze,Te.width,Te.height,Te.depth),Re)if(U.layerUpdates.size>0){let Me=Pu(Te.width,Te.height,U.format,U.type);for(let _e of U.layerUpdates){let Ve=Te.data.subarray(_e*Me/Te.data.BYTES_PER_ELEMENT,(_e+1)*Me/Te.data.BYTES_PER_ELEMENT);t.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,_e,Te.width,Te.height,1,Ue,rt,Ve)}U.clearLayerUpdates()}else t.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,0,Te.width,Te.height,Te.depth,Ue,rt,Te.data)}else t.texImage3D(i.TEXTURE_2D_ARRAY,0,Ze,Te.width,Te.height,Te.depth,0,Ue,rt,Te.data);else if(U.isData3DTexture)Z?(Ee&&t.texStorage3D(i.TEXTURE_3D,He,Ze,Te.width,Te.height,Te.depth),Re&&t.texSubImage3D(i.TEXTURE_3D,0,0,0,0,Te.width,Te.height,Te.depth,Ue,rt,Te.data)):t.texImage3D(i.TEXTURE_3D,0,Ze,Te.width,Te.height,Te.depth,0,Ue,rt,Te.data);else if(U.isFramebufferTexture){if(Ee)if(Z)t.texStorage2D(i.TEXTURE_2D,He,Ze,Te.width,Te.height);else{let Me=Te.width,_e=Te.height;for(let Ve=0;Ve<He;Ve++)t.texImage2D(i.TEXTURE_2D,Ve,Ze,Me,_e,0,Ue,rt,null),Me>>=1,_e>>=1}}else if(ct.length>0){if(Z&&Ee){let Me=Ct(ct[0]);t.texStorage2D(i.TEXTURE_2D,He,Ze,Me.width,Me.height)}for(let Me=0,_e=ct.length;Me<_e;Me++)Fe=ct[Me],Z?Re&&t.texSubImage2D(i.TEXTURE_2D,Me,0,0,Ue,rt,Fe):t.texImage2D(i.TEXTURE_2D,Me,Ze,Ue,rt,Fe);U.generateMipmaps=!1}else if(Z){if(Ee){let Me=Ct(Te);t.texStorage2D(i.TEXTURE_2D,He,Ze,Me.width,Me.height)}Re&&t.texSubImage2D(i.TEXTURE_2D,0,0,0,Ue,rt,Te)}else t.texImage2D(i.TEXTURE_2D,0,Ze,Ue,rt,Te);y(U)&&v(pe),ke.__version=oe.version,U.onUpdate&&U.onUpdate(U)}V.__version=U.version}function ce(V,U,ie){if(U.image.length!==6)return;let pe=qe(V,U),ye=U.source;t.bindTexture(i.TEXTURE_CUBE_MAP,V.__webglTexture,i.TEXTURE0+ie);let oe=n.get(ye);if(ye.version!==oe.__version||pe===!0){t.activeTexture(i.TEXTURE0+ie);let ke=bt.getPrimaries(bt.workingColorSpace),Ae=U.colorSpace===tr?null:bt.getPrimaries(U.colorSpace),$e=U.colorSpace===tr||ke===Ae?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,U.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,U.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,U.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,$e);let Ye=U.isCompressedTexture||U.image[0].isCompressedTexture,Te=U.image[0]&&U.image[0].isDataTexture,Ue=[];for(let _e=0;_e<6;_e++)!Ye&&!Te?Ue[_e]=b(U.image[_e],!0,r.maxCubemapSize):Ue[_e]=Te?U.image[_e].image:U.image[_e],Ue[_e]=Vt(U,Ue[_e]);let rt=Ue[0],Ze=o.convert(U.format,U.colorSpace),Fe=o.convert(U.type),ct=E(U.internalFormat,Ze,Fe,U.colorSpace),Z=U.isVideoTexture!==!0,Ee=oe.__version===void 0||pe===!0,Re=ye.dataReady,He=P(U,rt);Ne(i.TEXTURE_CUBE_MAP,U);let Me;if(Ye){Z&&Ee&&t.texStorage2D(i.TEXTURE_CUBE_MAP,He,ct,rt.width,rt.height);for(let _e=0;_e<6;_e++){Me=Ue[_e].mipmaps;for(let Ve=0;Ve<Me.length;Ve++){let se=Me[Ve];U.format!==Rn?Ze!==null?Z?Re&&t.compressedTexSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve,0,0,se.width,se.height,Ze,se.data):t.compressedTexImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve,ct,se.width,se.height,0,se.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .setTextureCube()"):Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve,0,0,se.width,se.height,Ze,Fe,se.data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve,ct,se.width,se.height,0,Ze,Fe,se.data)}}}else{if(Me=U.mipmaps,Z&&Ee){Me.length>0&&He++;let _e=Ct(Ue[0]);t.texStorage2D(i.TEXTURE_CUBE_MAP,He,ct,_e.width,_e.height)}for(let _e=0;_e<6;_e++)if(Te){Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,0,0,Ue[_e].width,Ue[_e].height,Ze,Fe,Ue[_e].data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,ct,Ue[_e].width,Ue[_e].height,0,Ze,Fe,Ue[_e].data);for(let Ve=0;Ve<Me.length;Ve++){let ue=Me[Ve].image[_e].image;Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve+1,0,0,ue.width,ue.height,Ze,Fe,ue.data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve+1,ct,ue.width,ue.height,0,Ze,Fe,ue.data)}}else{Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,0,0,Ze,Fe,Ue[_e]):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,0,ct,Ze,Fe,Ue[_e]);for(let Ve=0;Ve<Me.length;Ve++){let se=Me[Ve];Z?Re&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve+1,0,0,Ze,Fe,se.image[_e]):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+_e,Ve+1,ct,Ze,Fe,se.image[_e])}}}y(U)&&v(i.TEXTURE_CUBE_MAP),oe.__version=ye.version,U.onUpdate&&U.onUpdate(U)}V.__version=U.version}function be(V,U,ie,pe,ye,oe){let ke=o.convert(ie.format,ie.colorSpace),Ae=o.convert(ie.type),$e=E(ie.internalFormat,ke,Ae,ie.colorSpace),Ye=n.get(U),Te=n.get(ie);if(Te.__renderTarget=U,!Ye.__hasExternalTextures){let Ue=Math.max(1,U.width>>oe),rt=Math.max(1,U.height>>oe);ye===i.TEXTURE_3D||ye===i.TEXTURE_2D_ARRAY?t.texImage3D(ye,oe,$e,Ue,rt,U.depth,0,ke,Ae,null):t.texImage2D(ye,oe,$e,Ue,rt,0,ke,Ae,null)}t.bindFramebuffer(i.FRAMEBUFFER,V),Be(U)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,pe,ye,Te.__webglTexture,0,At(U)):(ye===i.TEXTURE_2D||ye>=i.TEXTURE_CUBE_MAP_POSITIVE_X&&ye<=i.TEXTURE_CUBE_MAP_NEGATIVE_Z)&&i.framebufferTexture2D(i.FRAMEBUFFER,pe,ye,Te.__webglTexture,oe),t.bindFramebuffer(i.FRAMEBUFFER,null)}function De(V,U,ie){if(i.bindRenderbuffer(i.RENDERBUFFER,V),U.depthBuffer){let pe=U.depthTexture,ye=pe&&pe.isDepthTexture?pe.type:null,oe=M(U.stencilBuffer,ye),ke=U.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,Ae=At(U);Be(U)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Ae,oe,U.width,U.height):ie?i.renderbufferStorageMultisample(i.RENDERBUFFER,Ae,oe,U.width,U.height):i.renderbufferStorage(i.RENDERBUFFER,oe,U.width,U.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,ke,i.RENDERBUFFER,V)}else{let pe=U.textures;for(let ye=0;ye<pe.length;ye++){let oe=pe[ye],ke=o.convert(oe.format,oe.colorSpace),Ae=o.convert(oe.type),$e=E(oe.internalFormat,ke,Ae,oe.colorSpace),Ye=At(U);ie&&Be(U)===!1?i.renderbufferStorageMultisample(i.RENDERBUFFER,Ye,$e,U.width,U.height):Be(U)?l.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,Ye,$e,U.width,U.height):i.renderbufferStorage(i.RENDERBUFFER,$e,U.width,U.height)}}i.bindRenderbuffer(i.RENDERBUFFER,null)}function Ce(V,U){if(U&&U.isWebGLCubeRenderTarget)throw new Error("Depth Texture with cube render targets is not supported");if(t.bindFramebuffer(i.FRAMEBUFFER,V),!(U.depthTexture&&U.depthTexture.isDepthTexture))throw new Error("renderTarget.depthTexture must be an instance of THREE.DepthTexture");let pe=n.get(U.depthTexture);pe.__renderTarget=U,(!pe.__webglTexture||U.depthTexture.image.width!==U.width||U.depthTexture.image.height!==U.height)&&(U.depthTexture.image.width=U.width,U.depthTexture.image.height=U.height,U.depthTexture.needsUpdate=!0),Y(U.depthTexture,0);let ye=pe.__webglTexture,oe=At(U);if(U.depthTexture.format===Is)Be(U)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,ye,0,oe):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,ye,0);else if(U.depthTexture.format===Vs)Be(U)?l.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,ye,0,oe):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,ye,0);else throw new Error("Unknown depthTexture format")}function me(V){let U=n.get(V),ie=V.isWebGLCubeRenderTarget===!0;if(U.__boundDepthTexture!==V.depthTexture){let pe=V.depthTexture;if(U.__depthDisposeCallback&&U.__depthDisposeCallback(),pe){let ye=()=>{delete U.__boundDepthTexture,delete U.__depthDisposeCallback,pe.removeEventListener("dispose",ye)};pe.addEventListener("dispose",ye),U.__depthDisposeCallback=ye}U.__boundDepthTexture=pe}if(V.depthTexture&&!U.__autoAllocateDepthBuffer){if(ie)throw new Error("target.depthTexture not supported in Cube render targets");let pe=V.texture.mipmaps;pe&&pe.length>0?Ce(U.__webglFramebuffer[0],V):Ce(U.__webglFramebuffer,V)}else if(ie){U.__webglDepthbuffer=[];for(let pe=0;pe<6;pe++)if(t.bindFramebuffer(i.FRAMEBUFFER,U.__webglFramebuffer[pe]),U.__webglDepthbuffer[pe]===void 0)U.__webglDepthbuffer[pe]=i.createRenderbuffer(),De(U.__webglDepthbuffer[pe],V,!1);else{let ye=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,oe=U.__webglDepthbuffer[pe];i.bindRenderbuffer(i.RENDERBUFFER,oe),i.framebufferRenderbuffer(i.FRAMEBUFFER,ye,i.RENDERBUFFER,oe)}}else{let pe=V.texture.mipmaps;if(pe&&pe.length>0?t.bindFramebuffer(i.FRAMEBUFFER,U.__webglFramebuffer[0]):t.bindFramebuffer(i.FRAMEBUFFER,U.__webglFramebuffer),U.__webglDepthbuffer===void 0)U.__webglDepthbuffer=i.createRenderbuffer(),De(U.__webglDepthbuffer,V,!1);else{let ye=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,oe=U.__webglDepthbuffer;i.bindRenderbuffer(i.RENDERBUFFER,oe),i.framebufferRenderbuffer(i.FRAMEBUFFER,ye,i.RENDERBUFFER,oe)}}t.bindFramebuffer(i.FRAMEBUFFER,null)}function Pe(V,U,ie){let pe=n.get(V);U!==void 0&&be(pe.__webglFramebuffer,V,V.texture,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,0),ie!==void 0&&me(V)}function W(V){let U=V.texture,ie=n.get(V),pe=n.get(U);V.addEventListener("dispose",O);let ye=V.textures,oe=V.isWebGLCubeRenderTarget===!0,ke=ye.length>1;if(ke||(pe.__webglTexture===void 0&&(pe.__webglTexture=i.createTexture()),pe.__version=U.version,c.memory.textures++),oe){ie.__webglFramebuffer=[];for(let Ae=0;Ae<6;Ae++)if(U.mipmaps&&U.mipmaps.length>0){ie.__webglFramebuffer[Ae]=[];for(let $e=0;$e<U.mipmaps.length;$e++)ie.__webglFramebuffer[Ae][$e]=i.createFramebuffer()}else ie.__webglFramebuffer[Ae]=i.createFramebuffer()}else{if(U.mipmaps&&U.mipmaps.length>0){ie.__webglFramebuffer=[];for(let Ae=0;Ae<U.mipmaps.length;Ae++)ie.__webglFramebuffer[Ae]=i.createFramebuffer()}else ie.__webglFramebuffer=i.createFramebuffer();if(ke)for(let Ae=0,$e=ye.length;Ae<$e;Ae++){let Ye=n.get(ye[Ae]);Ye.__webglTexture===void 0&&(Ye.__webglTexture=i.createTexture(),c.memory.textures++)}if(V.samples>0&&Be(V)===!1){ie.__webglMultisampledFramebuffer=i.createFramebuffer(),ie.__webglColorRenderbuffer=[],t.bindFramebuffer(i.FRAMEBUFFER,ie.__webglMultisampledFramebuffer);for(let Ae=0;Ae<ye.length;Ae++){let $e=ye[Ae];ie.__webglColorRenderbuffer[Ae]=i.createRenderbuffer(),i.bindRenderbuffer(i.RENDERBUFFER,ie.__webglColorRenderbuffer[Ae]);let Ye=o.convert($e.format,$e.colorSpace),Te=o.convert($e.type),Ue=E($e.internalFormat,Ye,Te,$e.colorSpace,V.isXRRenderTarget===!0),rt=At(V);i.renderbufferStorageMultisample(i.RENDERBUFFER,rt,Ue,V.width,V.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ae,i.RENDERBUFFER,ie.__webglColorRenderbuffer[Ae])}i.bindRenderbuffer(i.RENDERBUFFER,null),V.depthBuffer&&(ie.__webglDepthRenderbuffer=i.createRenderbuffer(),De(ie.__webglDepthRenderbuffer,V,!0)),t.bindFramebuffer(i.FRAMEBUFFER,null)}}if(oe){t.bindTexture(i.TEXTURE_CUBE_MAP,pe.__webglTexture),Ne(i.TEXTURE_CUBE_MAP,U);for(let Ae=0;Ae<6;Ae++)if(U.mipmaps&&U.mipmaps.length>0)for(let $e=0;$e<U.mipmaps.length;$e++)be(ie.__webglFramebuffer[Ae][$e],V,U,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Ae,$e);else be(ie.__webglFramebuffer[Ae],V,U,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+Ae,0);y(U)&&v(i.TEXTURE_CUBE_MAP),t.unbindTexture()}else if(ke){for(let Ae=0,$e=ye.length;Ae<$e;Ae++){let Ye=ye[Ae],Te=n.get(Ye),Ue=i.TEXTURE_2D;(V.isWebGL3DRenderTarget||V.isWebGLArrayRenderTarget)&&(Ue=V.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),t.bindTexture(Ue,Te.__webglTexture),Ne(Ue,Ye),be(ie.__webglFramebuffer,V,Ye,i.COLOR_ATTACHMENT0+Ae,Ue,0),y(Ye)&&v(Ue)}t.unbindTexture()}else{let Ae=i.TEXTURE_2D;if((V.isWebGL3DRenderTarget||V.isWebGLArrayRenderTarget)&&(Ae=V.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),t.bindTexture(Ae,pe.__webglTexture),Ne(Ae,U),U.mipmaps&&U.mipmaps.length>0)for(let $e=0;$e<U.mipmaps.length;$e++)be(ie.__webglFramebuffer[$e],V,U,i.COLOR_ATTACHMENT0,Ae,$e);else be(ie.__webglFramebuffer,V,U,i.COLOR_ATTACHMENT0,Ae,0);y(U)&&v(Ae),t.unbindTexture()}V.depthBuffer&&me(V)}function at(V){let U=V.textures;for(let ie=0,pe=U.length;ie<pe;ie++){let ye=U[ie];if(y(ye)){let oe=T(V),ke=n.get(ye).__webglTexture;t.bindTexture(oe,ke),v(oe),t.unbindTexture()}}}let Ge=[],je=[];function ze(V){if(V.samples>0){if(Be(V)===!1){let U=V.textures,ie=V.width,pe=V.height,ye=i.COLOR_BUFFER_BIT,oe=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,ke=n.get(V),Ae=U.length>1;if(Ae)for(let Ye=0;Ye<U.length;Ye++)t.bindFramebuffer(i.FRAMEBUFFER,ke.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.RENDERBUFFER,null),t.bindFramebuffer(i.FRAMEBUFFER,ke.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.TEXTURE_2D,null,0);t.bindFramebuffer(i.READ_FRAMEBUFFER,ke.__webglMultisampledFramebuffer);let $e=V.texture.mipmaps;$e&&$e.length>0?t.bindFramebuffer(i.DRAW_FRAMEBUFFER,ke.__webglFramebuffer[0]):t.bindFramebuffer(i.DRAW_FRAMEBUFFER,ke.__webglFramebuffer);for(let Ye=0;Ye<U.length;Ye++){if(V.resolveDepthBuffer&&(V.depthBuffer&&(ye|=i.DEPTH_BUFFER_BIT),V.stencilBuffer&&V.resolveStencilBuffer&&(ye|=i.STENCIL_BUFFER_BIT)),Ae){i.framebufferRenderbuffer(i.READ_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.RENDERBUFFER,ke.__webglColorRenderbuffer[Ye]);let Te=n.get(U[Ye]).__webglTexture;i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,Te,0)}i.blitFramebuffer(0,0,ie,pe,0,0,ie,pe,ye,i.NEAREST),u===!0&&(Ge.length=0,je.length=0,Ge.push(i.COLOR_ATTACHMENT0+Ye),V.depthBuffer&&V.resolveDepthBuffer===!1&&(Ge.push(oe),je.push(oe),i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,je)),i.invalidateFramebuffer(i.READ_FRAMEBUFFER,Ge))}if(t.bindFramebuffer(i.READ_FRAMEBUFFER,null),t.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),Ae)for(let Ye=0;Ye<U.length;Ye++){t.bindFramebuffer(i.FRAMEBUFFER,ke.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.RENDERBUFFER,ke.__webglColorRenderbuffer[Ye]);let Te=n.get(U[Ye]).__webglTexture;t.bindFramebuffer(i.FRAMEBUFFER,ke.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+Ye,i.TEXTURE_2D,Te,0)}t.bindFramebuffer(i.DRAW_FRAMEBUFFER,ke.__webglMultisampledFramebuffer)}else if(V.depthBuffer&&V.resolveDepthBuffer===!1&&u){let U=V.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT;i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,[U])}}}function At(V){return Math.min(r.maxSamples,V.samples)}function Be(V){let U=n.get(V);return V.samples>0&&e.has("WEBGL_multisampled_render_to_texture")===!0&&U.__useRenderToTexture!==!1}function ht(V){let U=c.render.frame;p.get(V)!==U&&(p.set(V,U),V.update())}function Vt(V,U){let ie=V.colorSpace,pe=V.format,ye=V.type;return V.isCompressedTexture===!0||V.isVideoTexture===!0||ie!==Gr&&ie!==tr&&(bt.getTransfer(ie)===Pt?(pe!==Rn||ye!==fi)&&console.warn("THREE.WebGLTextures: sRGB encoded textures have to use RGBAFormat and UnsignedByteType."):console.error("THREE.WebGLTextures: Unsupported texture color space:",ie)),U}function Ct(V){return typeof HTMLImageElement<"u"&&V instanceof HTMLImageElement?(h.width=V.naturalWidth||V.width,h.height=V.naturalHeight||V.height):typeof VideoFrame<"u"&&V instanceof VideoFrame?(h.width=V.displayWidth,h.height=V.displayHeight):(h.width=V.width,h.height=V.height),h}this.allocateTextureUnit=G,this.resetTextureUnits=N,this.setTexture2D=Y,this.setTexture2DArray=q,this.setTexture3D=$,this.setTextureCube=H,this.rebindTextures=Pe,this.setupRenderTarget=W,this.updateRenderTargetMipmap=at,this.updateMultisampleRenderTarget=ze,this.setupDepthRenderbuffer=me,this.setupFrameBufferTexture=be,this.useMultisampledRTT=Be}function qM(i,e){function t(n,r=tr){let o,c=bt.getTransfer(r);if(n===fi)return i.UNSIGNED_BYTE;if(n===Hc)return i.UNSIGNED_SHORT_4_4_4_4;if(n===Gc)return i.UNSIGNED_SHORT_5_5_5_1;if(n===yu)return i.UNSIGNED_INT_5_9_9_9_REV;if(n===xu)return i.UNSIGNED_INT_10F_11F_11F_REV;if(n===_u)return i.BYTE;if(n===vu)return i.SHORT;if(n===ks)return i.UNSIGNED_SHORT;if(n===Vc)return i.INT;if(n===Sr)return i.UNSIGNED_INT;if(n===di)return i.FLOAT;if(n===Bs)return i.HALF_FLOAT;if(n===Su)return i.ALPHA;if(n===bu)return i.RGB;if(n===Rn)return i.RGBA;if(n===Is)return i.DEPTH_COMPONENT;if(n===Vs)return i.DEPTH_STENCIL;if(n===Wc)return i.RED;if(n===Xc)return i.RED_INTEGER;if(n===Mu)return i.RG;if(n===qc)return i.RG_INTEGER;if(n===$c)return i.RGBA_INTEGER;if(n===Yo||n===Zo||n===Jo||n===jo)if(c===Pt)if(o=e.get("WEBGL_compressed_texture_s3tc_srgb"),o!==null){if(n===Yo)return o.COMPRESSED_SRGB_S3TC_DXT1_EXT;if(n===Zo)return o.COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT;if(n===Jo)return o.COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT;if(n===jo)return o.COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT}else return null;else if(o=e.get("WEBGL_compressed_texture_s3tc"),o!==null){if(n===Yo)return o.COMPRESSED_RGB_S3TC_DXT1_EXT;if(n===Zo)return o.COMPRESSED_RGBA_S3TC_DXT1_EXT;if(n===Jo)return o.COMPRESSED_RGBA_S3TC_DXT3_EXT;if(n===jo)return o.COMPRESSED_RGBA_S3TC_DXT5_EXT}else return null;if(n===Yc||n===Zc||n===Jc||n===jc)if(o=e.get("WEBGL_compressed_texture_pvrtc"),o!==null){if(n===Yc)return o.COMPRESSED_RGB_PVRTC_4BPPV1_IMG;if(n===Zc)return o.COMPRESSED_RGB_PVRTC_2BPPV1_IMG;if(n===Jc)return o.COMPRESSED_RGBA_PVRTC_4BPPV1_IMG;if(n===jc)return o.COMPRESSED_RGBA_PVRTC_2BPPV1_IMG}else return null;if(n===Kc||n===Qc||n===el)if(o=e.get("WEBGL_compressed_texture_etc"),o!==null){if(n===Kc||n===Qc)return c===Pt?o.COMPRESSED_SRGB8_ETC2:o.COMPRESSED_RGB8_ETC2;if(n===el)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ETC2_EAC:o.COMPRESSED_RGBA8_ETC2_EAC}else return null;if(n===tl||n===nl||n===il||n===rl||n===sl||n===ol||n===al||n===cl||n===ll||n===hl||n===ul||n===fl||n===dl||n===pl)if(o=e.get("WEBGL_compressed_texture_astc"),o!==null){if(n===tl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_4x4_KHR:o.COMPRESSED_RGBA_ASTC_4x4_KHR;if(n===nl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_5x4_KHR:o.COMPRESSED_RGBA_ASTC_5x4_KHR;if(n===il)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_5x5_KHR:o.COMPRESSED_RGBA_ASTC_5x5_KHR;if(n===rl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_6x5_KHR:o.COMPRESSED_RGBA_ASTC_6x5_KHR;if(n===sl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_6x6_KHR:o.COMPRESSED_RGBA_ASTC_6x6_KHR;if(n===ol)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_8x5_KHR:o.COMPRESSED_RGBA_ASTC_8x5_KHR;if(n===al)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_8x6_KHR:o.COMPRESSED_RGBA_ASTC_8x6_KHR;if(n===cl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_8x8_KHR:o.COMPRESSED_RGBA_ASTC_8x8_KHR;if(n===ll)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_10x5_KHR:o.COMPRESSED_RGBA_ASTC_10x5_KHR;if(n===hl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_10x6_KHR:o.COMPRESSED_RGBA_ASTC_10x6_KHR;if(n===ul)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_10x8_KHR:o.COMPRESSED_RGBA_ASTC_10x8_KHR;if(n===fl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_10x10_KHR:o.COMPRESSED_RGBA_ASTC_10x10_KHR;if(n===dl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_12x10_KHR:o.COMPRESSED_RGBA_ASTC_12x10_KHR;if(n===pl)return c===Pt?o.COMPRESSED_SRGB8_ALPHA8_ASTC_12x12_KHR:o.COMPRESSED_RGBA_ASTC_12x12_KHR}else return null;if(n===ml||n===gl||n===_l)if(o=e.get("EXT_texture_compression_bptc"),o!==null){if(n===ml)return c===Pt?o.COMPRESSED_SRGB_ALPHA_BPTC_UNORM_EXT:o.COMPRESSED_RGBA_BPTC_UNORM_EXT;if(n===gl)return o.COMPRESSED_RGB_BPTC_SIGNED_FLOAT_EXT;if(n===_l)return o.COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT_EXT}else return null;if(n===vl||n===yl||n===xl||n===Sl)if(o=e.get("EXT_texture_compression_rgtc"),o!==null){if(n===vl)return o.COMPRESSED_RED_RGTC1_EXT;if(n===yl)return o.COMPRESSED_SIGNED_RED_RGTC1_EXT;if(n===xl)return o.COMPRESSED_RED_GREEN_RGTC2_EXT;if(n===Sl)return o.COMPRESSED_SIGNED_RED_GREEN_RGTC2_EXT}else return null;return n===zs?i.UNSIGNED_INT_24_8:i[n]!==void 0?i[n]:null}return{convert:t}}var $M=`
void main() {

	gl_Position = vec4( position, 1.0 );

}`,YM=`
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

}`,Gu=class{constructor(){this.texture=null,this.mesh=null,this.depthNear=0,this.depthFar=0}init(e,t){if(this.texture===null){let n=new No(e.texture);(e.depthNear!==t.depthNear||e.depthFar!==t.depthFar)&&(this.depthNear=e.depthNear,this.depthFar=e.depthFar),this.texture=n}}getMesh(e){if(this.texture!==null&&this.mesh===null){let t=e.cameras[0].viewport,n=new hi({vertexShader:$M,fragmentShader:YM,uniforms:{depthColor:{value:this.texture},depthWidth:{value:t.z},depthHeight:{value:t.w}}});this.mesh=new kt(new vr(20,20),n)}return this.mesh}reset(){this.texture=null,this.mesh=null}getDepthTexture(){return this.texture}},Wu=class extends ji{constructor(e,t){super();let n=this,r=null,o=1,c=null,l="local-floor",u=1,h=null,p=null,d=null,m=null,g=null,x=null,b=typeof XRWebGLBinding<"u",y=new Gu,v={},T=t.getContextAttributes(),E=null,M=null,P=[],C=[],O=new ft,F=null,R=new yn;R.viewport=new Rt;let A=new yn;A.viewport=new Rt;let B=[R,A],N=new Rc,G=null,X=null;this.cameraAutoUpdate=!0,this.enabled=!1,this.isPresenting=!1,this.getController=function(he){let ce=P[he];return ce===void 0&&(ce=new Ls,P[he]=ce),ce.getTargetRaySpace()},this.getControllerGrip=function(he){let ce=P[he];return ce===void 0&&(ce=new Ls,P[he]=ce),ce.getGripSpace()},this.getHand=function(he){let ce=P[he];return ce===void 0&&(ce=new Ls,P[he]=ce),ce.getHandSpace()};function Y(he){let ce=C.indexOf(he.inputSource);if(ce===-1)return;let be=P[ce];be!==void 0&&(be.update(he.inputSource,he.frame,h||c),be.dispatchEvent({type:he.type,data:he.inputSource}))}function q(){r.removeEventListener("select",Y),r.removeEventListener("selectstart",Y),r.removeEventListener("selectend",Y),r.removeEventListener("squeeze",Y),r.removeEventListener("squeezestart",Y),r.removeEventListener("squeezeend",Y),r.removeEventListener("end",q),r.removeEventListener("inputsourceschange",$);for(let he=0;he<P.length;he++){let ce=C[he];ce!==null&&(C[he]=null,P[he].disconnect(ce))}G=null,X=null,y.reset();for(let he in v)delete v[he];e.setRenderTarget(E),g=null,m=null,d=null,r=null,M=null,et.stop(),n.isPresenting=!1,e.setPixelRatio(F),e.setSize(O.width,O.height,!1),n.dispatchEvent({type:"sessionend"})}this.setFramebufferScaleFactor=function(he){o=he,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change framebuffer scale while presenting.")},this.setReferenceSpaceType=function(he){l=he,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change reference space type while presenting.")},this.getReferenceSpace=function(){return h||c},this.setReferenceSpace=function(he){h=he},this.getBaseLayer=function(){return m!==null?m:g},this.getBinding=function(){return d===null&&b&&(d=new XRWebGLBinding(r,t)),d},this.getFrame=function(){return x},this.getSession=function(){return r},this.setSession=async function(he){if(r=he,r!==null){if(E=e.getRenderTarget(),r.addEventListener("select",Y),r.addEventListener("selectstart",Y),r.addEventListener("selectend",Y),r.addEventListener("squeeze",Y),r.addEventListener("squeezestart",Y),r.addEventListener("squeezeend",Y),r.addEventListener("end",q),r.addEventListener("inputsourceschange",$),T.xrCompatible!==!0&&await t.makeXRCompatible(),F=e.getPixelRatio(),e.getSize(O),b&&"createProjectionLayer"in XRWebGLBinding.prototype){let be=null,De=null,Ce=null;T.depth&&(Ce=T.stencil?t.DEPTH24_STENCIL8:t.DEPTH_COMPONENT24,be=T.stencil?Vs:Is,De=T.stencil?zs:Sr);let me={colorFormat:t.RGBA8,depthFormat:Ce,scaleFactor:o};d=this.getBinding(),m=d.createProjectionLayer(me),r.updateRenderState({layers:[m]}),e.setPixelRatio(1),e.setSize(m.textureWidth,m.textureHeight,!1),M=new Pi(m.textureWidth,m.textureHeight,{format:Rn,type:fi,depthTexture:new Uo(m.textureWidth,m.textureHeight,De,void 0,void 0,void 0,void 0,void 0,void 0,be),stencilBuffer:T.stencil,colorSpace:e.outputColorSpace,samples:T.antialias?4:0,resolveDepthBuffer:m.ignoreDepthValues===!1,resolveStencilBuffer:m.ignoreDepthValues===!1})}else{let be={antialias:T.antialias,alpha:!0,depth:T.depth,stencil:T.stencil,framebufferScaleFactor:o};g=new XRWebGLLayer(r,t,be),r.updateRenderState({baseLayer:g}),e.setPixelRatio(1),e.setSize(g.framebufferWidth,g.framebufferHeight,!1),M=new Pi(g.framebufferWidth,g.framebufferHeight,{format:Rn,type:fi,colorSpace:e.outputColorSpace,stencilBuffer:T.stencil,resolveDepthBuffer:g.ignoreDepthValues===!1,resolveStencilBuffer:g.ignoreDepthValues===!1})}M.isXRRenderTarget=!0,this.setFoveation(u),h=null,c=await r.requestReferenceSpace(l),et.setContext(r),et.start(),n.isPresenting=!0,n.dispatchEvent({type:"sessionstart"})}},this.getEnvironmentBlendMode=function(){if(r!==null)return r.environmentBlendMode},this.getDepthTexture=function(){return y.getDepthTexture()};function $(he){for(let ce=0;ce<he.removed.length;ce++){let be=he.removed[ce],De=C.indexOf(be);De>=0&&(C[De]=null,P[De].disconnect(be))}for(let ce=0;ce<he.added.length;ce++){let be=he.added[ce],De=C.indexOf(be);if(De===-1){for(let me=0;me<P.length;me++)if(me>=C.length){C.push(be),De=me;break}else if(C[me]===null){C[me]=be,De=me;break}if(De===-1)break}let Ce=P[De];Ce&&Ce.connect(be)}}let H=new j,K=new j;function re(he,ce,be){H.setFromMatrixPosition(ce.matrixWorld),K.setFromMatrixPosition(be.matrixWorld);let De=H.distanceTo(K),Ce=ce.projectionMatrix.elements,me=be.projectionMatrix.elements,Pe=Ce[14]/(Ce[10]-1),W=Ce[14]/(Ce[10]+1),at=(Ce[9]+1)/Ce[5],Ge=(Ce[9]-1)/Ce[5],je=(Ce[8]-1)/Ce[0],ze=(me[8]+1)/me[0],At=Pe*je,Be=Pe*ze,ht=De/(-je+ze),Vt=ht*-je;if(ce.matrixWorld.decompose(he.position,he.quaternion,he.scale),he.translateX(Vt),he.translateZ(ht),he.matrixWorld.compose(he.position,he.quaternion,he.scale),he.matrixWorldInverse.copy(he.matrixWorld).invert(),Ce[10]===-1)he.projectionMatrix.copy(ce.projectionMatrix),he.projectionMatrixInverse.copy(ce.projectionMatrixInverse);else{let Ct=Pe+ht,V=W+ht,U=At-Vt,ie=Be+(De-Vt),pe=at*W/V*Ct,ye=Ge*W/V*Ct;he.projectionMatrix.makePerspective(U,ie,pe,ye,Ct,V),he.projectionMatrixInverse.copy(he.projectionMatrix).invert()}}function ge(he,ce){ce===null?he.matrixWorld.copy(he.matrix):he.matrixWorld.multiplyMatrices(ce.matrixWorld,he.matrix),he.matrixWorldInverse.copy(he.matrixWorld).invert()}this.updateCamera=function(he){if(r===null)return;let ce=he.near,be=he.far;y.texture!==null&&(y.depthNear>0&&(ce=y.depthNear),y.depthFar>0&&(be=y.depthFar)),N.near=A.near=R.near=ce,N.far=A.far=R.far=be,(G!==N.near||X!==N.far)&&(r.updateRenderState({depthNear:N.near,depthFar:N.far}),G=N.near,X=N.far),N.layers.mask=he.layers.mask|6,R.layers.mask=N.layers.mask&3,A.layers.mask=N.layers.mask&5;let De=he.parent,Ce=N.cameras;ge(N,De);for(let me=0;me<Ce.length;me++)ge(Ce[me],De);Ce.length===2?re(N,R,A):N.projectionMatrix.copy(R.projectionMatrix),Ne(he,N,De)};function Ne(he,ce,be){be===null?he.matrix.copy(ce.matrixWorld):(he.matrix.copy(be.matrixWorld),he.matrix.invert(),he.matrix.multiply(ce.matrixWorld)),he.matrix.decompose(he.position,he.quaternion,he.scale),he.updateMatrixWorld(!0),he.projectionMatrix.copy(ce.projectionMatrix),he.projectionMatrixInverse.copy(ce.projectionMatrixInverse),he.isPerspectiveCamera&&(he.fov=hc*2*Math.atan(1/he.projectionMatrix.elements[5]),he.zoom=1)}this.getCamera=function(){return N},this.getFoveation=function(){if(!(m===null&&g===null))return u},this.setFoveation=function(he){u=he,m!==null&&(m.fixedFoveation=he),g!==null&&g.fixedFoveation!==void 0&&(g.fixedFoveation=he)},this.hasDepthSensing=function(){return y.texture!==null},this.getDepthSensingMesh=function(){return y.getMesh(N)},this.getCameraTexture=function(he){return v[he]};let qe=null;function ot(he,ce){if(p=ce.getViewerPose(h||c),x=ce,p!==null){let be=p.views;g!==null&&(e.setRenderTargetFramebuffer(M,g.framebuffer),e.setRenderTarget(M));let De=!1;be.length!==N.cameras.length&&(N.cameras.length=0,De=!0);for(let W=0;W<be.length;W++){let at=be[W],Ge=null;if(g!==null)Ge=g.getViewport(at);else{let ze=d.getViewSubImage(m,at);Ge=ze.viewport,W===0&&(e.setRenderTargetTextures(M,ze.colorTexture,ze.depthStencilTexture),e.setRenderTarget(M))}let je=B[W];je===void 0&&(je=new yn,je.layers.enable(W),je.viewport=new Rt,B[W]=je),je.matrix.fromArray(at.transform.matrix),je.matrix.decompose(je.position,je.quaternion,je.scale),je.projectionMatrix.fromArray(at.projectionMatrix),je.projectionMatrixInverse.copy(je.projectionMatrix).invert(),je.viewport.set(Ge.x,Ge.y,Ge.width,Ge.height),W===0&&(N.matrix.copy(je.matrix),N.matrix.decompose(N.position,N.quaternion,N.scale)),De===!0&&N.cameras.push(je)}let Ce=r.enabledFeatures;if(Ce&&Ce.includes("depth-sensing")&&r.depthUsage=="gpu-optimized"&&b){d=n.getBinding();let W=d.getDepthInformation(be[0]);W&&W.isValid&&W.texture&&y.init(W,r.renderState)}if(Ce&&Ce.includes("camera-access")&&b){e.state.unbindTexture(),d=n.getBinding();for(let W=0;W<be.length;W++){let at=be[W].camera;if(at){let Ge=v[at];Ge||(Ge=new No,v[at]=Ge);let je=d.getCameraImage(at);Ge.sourceTexture=je}}}}for(let be=0;be<P.length;be++){let De=C[be],Ce=P[be];De!==null&&Ce!==void 0&&Ce.update(De,ce,h||c)}qe&&qe(he,ce),ce.detectedPlanes&&n.dispatchEvent({type:"planesdetected",data:ce}),x=null}let et=new ym;et.setAnimationLoop(ot),this.setAnimationLoop=function(he){qe=he},this.dispose=function(){}}},Jr=new Sn,ZM=new Dt;function JM(i,e){function t(y,v){y.matrixAutoUpdate===!0&&y.updateMatrix(),v.value.copy(y.matrix)}function n(y,v){v.color.getRGB(y.fogColor.value,Au(i)),v.isFog?(y.fogNear.value=v.near,y.fogFar.value=v.far):v.isFogExp2&&(y.fogDensity.value=v.density)}function r(y,v,T,E,M){v.isMeshBasicMaterial||v.isMeshLambertMaterial?o(y,v):v.isMeshToonMaterial?(o(y,v),d(y,v)):v.isMeshPhongMaterial?(o(y,v),p(y,v)):v.isMeshStandardMaterial?(o(y,v),m(y,v),v.isMeshPhysicalMaterial&&g(y,v,M)):v.isMeshMatcapMaterial?(o(y,v),x(y,v)):v.isMeshDepthMaterial?o(y,v):v.isMeshDistanceMaterial?(o(y,v),b(y,v)):v.isMeshNormalMaterial?o(y,v):v.isLineBasicMaterial?(c(y,v),v.isLineDashedMaterial&&l(y,v)):v.isPointsMaterial?u(y,v,T,E):v.isSpriteMaterial?h(y,v):v.isShadowMaterial?(y.color.value.copy(v.color),y.opacity.value=v.opacity):v.isShaderMaterial&&(v.uniformsNeedUpdate=!1)}function o(y,v){y.opacity.value=v.opacity,v.color&&y.diffuse.value.copy(v.color),v.emissive&&y.emissive.value.copy(v.emissive).multiplyScalar(v.emissiveIntensity),v.map&&(y.map.value=v.map,t(v.map,y.mapTransform)),v.alphaMap&&(y.alphaMap.value=v.alphaMap,t(v.alphaMap,y.alphaMapTransform)),v.bumpMap&&(y.bumpMap.value=v.bumpMap,t(v.bumpMap,y.bumpMapTransform),y.bumpScale.value=v.bumpScale,v.side===cn&&(y.bumpScale.value*=-1)),v.normalMap&&(y.normalMap.value=v.normalMap,t(v.normalMap,y.normalMapTransform),y.normalScale.value.copy(v.normalScale),v.side===cn&&y.normalScale.value.negate()),v.displacementMap&&(y.displacementMap.value=v.displacementMap,t(v.displacementMap,y.displacementMapTransform),y.displacementScale.value=v.displacementScale,y.displacementBias.value=v.displacementBias),v.emissiveMap&&(y.emissiveMap.value=v.emissiveMap,t(v.emissiveMap,y.emissiveMapTransform)),v.specularMap&&(y.specularMap.value=v.specularMap,t(v.specularMap,y.specularMapTransform)),v.alphaTest>0&&(y.alphaTest.value=v.alphaTest);let T=e.get(v),E=T.envMap,M=T.envMapRotation;E&&(y.envMap.value=E,Jr.copy(M),Jr.x*=-1,Jr.y*=-1,Jr.z*=-1,E.isCubeTexture&&E.isRenderTargetTexture===!1&&(Jr.y*=-1,Jr.z*=-1),y.envMapRotation.value.setFromMatrix4(ZM.makeRotationFromEuler(Jr)),y.flipEnvMap.value=E.isCubeTexture&&E.isRenderTargetTexture===!1?-1:1,y.reflectivity.value=v.reflectivity,y.ior.value=v.ior,y.refractionRatio.value=v.refractionRatio),v.lightMap&&(y.lightMap.value=v.lightMap,y.lightMapIntensity.value=v.lightMapIntensity,t(v.lightMap,y.lightMapTransform)),v.aoMap&&(y.aoMap.value=v.aoMap,y.aoMapIntensity.value=v.aoMapIntensity,t(v.aoMap,y.aoMapTransform))}function c(y,v){y.diffuse.value.copy(v.color),y.opacity.value=v.opacity,v.map&&(y.map.value=v.map,t(v.map,y.mapTransform))}function l(y,v){y.dashSize.value=v.dashSize,y.totalSize.value=v.dashSize+v.gapSize,y.scale.value=v.scale}function u(y,v,T,E){y.diffuse.value.copy(v.color),y.opacity.value=v.opacity,y.size.value=v.size*T,y.scale.value=E*.5,v.map&&(y.map.value=v.map,t(v.map,y.uvTransform)),v.alphaMap&&(y.alphaMap.value=v.alphaMap,t(v.alphaMap,y.alphaMapTransform)),v.alphaTest>0&&(y.alphaTest.value=v.alphaTest)}function h(y,v){y.diffuse.value.copy(v.color),y.opacity.value=v.opacity,y.rotation.value=v.rotation,v.map&&(y.map.value=v.map,t(v.map,y.mapTransform)),v.alphaMap&&(y.alphaMap.value=v.alphaMap,t(v.alphaMap,y.alphaMapTransform)),v.alphaTest>0&&(y.alphaTest.value=v.alphaTest)}function p(y,v){y.specular.value.copy(v.specular),y.shininess.value=Math.max(v.shininess,1e-4)}function d(y,v){v.gradientMap&&(y.gradientMap.value=v.gradientMap)}function m(y,v){y.metalness.value=v.metalness,v.metalnessMap&&(y.metalnessMap.value=v.metalnessMap,t(v.metalnessMap,y.metalnessMapTransform)),y.roughness.value=v.roughness,v.roughnessMap&&(y.roughnessMap.value=v.roughnessMap,t(v.roughnessMap,y.roughnessMapTransform)),v.envMap&&(y.envMapIntensity.value=v.envMapIntensity)}function g(y,v,T){y.ior.value=v.ior,v.sheen>0&&(y.sheenColor.value.copy(v.sheenColor).multiplyScalar(v.sheen),y.sheenRoughness.value=v.sheenRoughness,v.sheenColorMap&&(y.sheenColorMap.value=v.sheenColorMap,t(v.sheenColorMap,y.sheenColorMapTransform)),v.sheenRoughnessMap&&(y.sheenRoughnessMap.value=v.sheenRoughnessMap,t(v.sheenRoughnessMap,y.sheenRoughnessMapTransform))),v.clearcoat>0&&(y.clearcoat.value=v.clearcoat,y.clearcoatRoughness.value=v.clearcoatRoughness,v.clearcoatMap&&(y.clearcoatMap.value=v.clearcoatMap,t(v.clearcoatMap,y.clearcoatMapTransform)),v.clearcoatRoughnessMap&&(y.clearcoatRoughnessMap.value=v.clearcoatRoughnessMap,t(v.clearcoatRoughnessMap,y.clearcoatRoughnessMapTransform)),v.clearcoatNormalMap&&(y.clearcoatNormalMap.value=v.clearcoatNormalMap,t(v.clearcoatNormalMap,y.clearcoatNormalMapTransform),y.clearcoatNormalScale.value.copy(v.clearcoatNormalScale),v.side===cn&&y.clearcoatNormalScale.value.negate())),v.dispersion>0&&(y.dispersion.value=v.dispersion),v.iridescence>0&&(y.iridescence.value=v.iridescence,y.iridescenceIOR.value=v.iridescenceIOR,y.iridescenceThicknessMinimum.value=v.iridescenceThicknessRange[0],y.iridescenceThicknessMaximum.value=v.iridescenceThicknessRange[1],v.iridescenceMap&&(y.iridescenceMap.value=v.iridescenceMap,t(v.iridescenceMap,y.iridescenceMapTransform)),v.iridescenceThicknessMap&&(y.iridescenceThicknessMap.value=v.iridescenceThicknessMap,t(v.iridescenceThicknessMap,y.iridescenceThicknessMapTransform))),v.transmission>0&&(y.transmission.value=v.transmission,y.transmissionSamplerMap.value=T.texture,y.transmissionSamplerSize.value.set(T.width,T.height),v.transmissionMap&&(y.transmissionMap.value=v.transmissionMap,t(v.transmissionMap,y.transmissionMapTransform)),y.thickness.value=v.thickness,v.thicknessMap&&(y.thicknessMap.value=v.thicknessMap,t(v.thicknessMap,y.thicknessMapTransform)),y.attenuationDistance.value=v.attenuationDistance,y.attenuationColor.value.copy(v.attenuationColor)),v.anisotropy>0&&(y.anisotropyVector.value.set(v.anisotropy*Math.cos(v.anisotropyRotation),v.anisotropy*Math.sin(v.anisotropyRotation)),v.anisotropyMap&&(y.anisotropyMap.value=v.anisotropyMap,t(v.anisotropyMap,y.anisotropyMapTransform))),y.specularIntensity.value=v.specularIntensity,y.specularColor.value.copy(v.specularColor),v.specularColorMap&&(y.specularColorMap.value=v.specularColorMap,t(v.specularColorMap,y.specularColorMapTransform)),v.specularIntensityMap&&(y.specularIntensityMap.value=v.specularIntensityMap,t(v.specularIntensityMap,y.specularIntensityMapTransform))}function x(y,v){v.matcap&&(y.matcap.value=v.matcap)}function b(y,v){let T=e.get(v).light;y.referencePosition.value.setFromMatrixPosition(T.matrixWorld),y.nearDistance.value=T.shadow.camera.near,y.farDistance.value=T.shadow.camera.far}return{refreshFogUniforms:n,refreshMaterialUniforms:r}}function jM(i,e,t,n){let r={},o={},c=[],l=i.getParameter(i.MAX_UNIFORM_BUFFER_BINDINGS);function u(T,E){let M=E.program;n.uniformBlockBinding(T,M)}function h(T,E){let M=r[T.id];M===void 0&&(x(T),M=p(T),r[T.id]=M,T.addEventListener("dispose",y));let P=E.program;n.updateUBOMapping(T,P);let C=e.render.frame;o[T.id]!==C&&(m(T),o[T.id]=C)}function p(T){let E=d();T.__bindingPointIndex=E;let M=i.createBuffer(),P=T.__size,C=T.usage;return i.bindBuffer(i.UNIFORM_BUFFER,M),i.bufferData(i.UNIFORM_BUFFER,P,C),i.bindBuffer(i.UNIFORM_BUFFER,null),i.bindBufferBase(i.UNIFORM_BUFFER,E,M),M}function d(){for(let T=0;T<l;T++)if(c.indexOf(T)===-1)return c.push(T),T;return console.error("THREE.WebGLRenderer: Maximum number of simultaneously usable uniforms groups reached."),0}function m(T){let E=r[T.id],M=T.uniforms,P=T.__cache;i.bindBuffer(i.UNIFORM_BUFFER,E);for(let C=0,O=M.length;C<O;C++){let F=Array.isArray(M[C])?M[C]:[M[C]];for(let R=0,A=F.length;R<A;R++){let B=F[R];if(g(B,C,R,P)===!0){let N=B.__offset,G=Array.isArray(B.value)?B.value:[B.value],X=0;for(let Y=0;Y<G.length;Y++){let q=G[Y],$=b(q);typeof q=="number"||typeof q=="boolean"?(B.__data[0]=q,i.bufferSubData(i.UNIFORM_BUFFER,N+X,B.__data)):q.isMatrix3?(B.__data[0]=q.elements[0],B.__data[1]=q.elements[1],B.__data[2]=q.elements[2],B.__data[3]=0,B.__data[4]=q.elements[3],B.__data[5]=q.elements[4],B.__data[6]=q.elements[5],B.__data[7]=0,B.__data[8]=q.elements[6],B.__data[9]=q.elements[7],B.__data[10]=q.elements[8],B.__data[11]=0):(q.toArray(B.__data,X),X+=$.storage/Float32Array.BYTES_PER_ELEMENT)}i.bufferSubData(i.UNIFORM_BUFFER,N,B.__data)}}}i.bindBuffer(i.UNIFORM_BUFFER,null)}function g(T,E,M,P){let C=T.value,O=E+"_"+M;if(P[O]===void 0)return typeof C=="number"||typeof C=="boolean"?P[O]=C:P[O]=C.clone(),!0;{let F=P[O];if(typeof C=="number"||typeof C=="boolean"){if(F!==C)return P[O]=C,!0}else if(F.equals(C)===!1)return F.copy(C),!0}return!1}function x(T){let E=T.uniforms,M=0,P=16;for(let O=0,F=E.length;O<F;O++){let R=Array.isArray(E[O])?E[O]:[E[O]];for(let A=0,B=R.length;A<B;A++){let N=R[A],G=Array.isArray(N.value)?N.value:[N.value];for(let X=0,Y=G.length;X<Y;X++){let q=G[X],$=b(q),H=M%P,K=H%$.boundary,re=H+K;M+=K,re!==0&&P-re<$.storage&&(M+=P-re),N.__data=new Float32Array($.storage/Float32Array.BYTES_PER_ELEMENT),N.__offset=M,M+=$.storage}}}let C=M%P;return C>0&&(M+=P-C),T.__size=M,T.__cache={},this}function b(T){let E={boundary:0,storage:0};return typeof T=="number"||typeof T=="boolean"?(E.boundary=4,E.storage=4):T.isVector2?(E.boundary=8,E.storage=8):T.isVector3||T.isColor?(E.boundary=16,E.storage=12):T.isVector4?(E.boundary=16,E.storage=16):T.isMatrix3?(E.boundary=48,E.storage=48):T.isMatrix4?(E.boundary=64,E.storage=64):T.isTexture?console.warn("THREE.WebGLRenderer: Texture samplers can not be part of an uniforms group."):console.warn("THREE.WebGLRenderer: Unsupported uniform value type.",T),E}function y(T){let E=T.target;E.removeEventListener("dispose",y);let M=c.indexOf(E.__bindingPointIndex);c.splice(M,1),i.deleteBuffer(r[E.id]),delete r[E.id],delete o[E.id]}function v(){for(let T in r)i.deleteBuffer(r[T]);c=[],r={},o={}}return{bind:u,update:h,dispose:v}}var vm=class{constructor(e={}){let{canvas:t=Wp(),context:n=null,depth:r=!0,stencil:o=!1,alpha:c=!1,antialias:l=!1,premultipliedAlpha:u=!0,preserveDrawingBuffer:h=!1,powerPreference:p="default",failIfMajorPerformanceCaveat:d=!1,reversedDepthBuffer:m=!1}=e;this.isWebGLRenderer=!0;let g;if(n!==null){if(typeof WebGLRenderingContext<"u"&&n instanceof WebGLRenderingContext)throw new Error("THREE.WebGLRenderer: WebGL 1 is not supported since r163.");g=n.getContextAttributes().alpha}else g=c;let x=new Uint32Array(4),b=new Int32Array(4),y=null,v=null,T=[],E=[];this.domElement=t,this.debug={checkShaderErrors:!0,onShaderError:null},this.autoClear=!0,this.autoClearColor=!0,this.autoClearDepth=!0,this.autoClearStencil=!0,this.sortObjects=!0,this.clippingPlanes=[],this.localClippingEnabled=!1,this.toneMapping=er,this.toneMappingExposure=1,this.transmissionResolutionScale=1;let M=this,P=!1;this._outputColorSpace=vn;let C=0,O=0,F=null,R=-1,A=null,B=new Rt,N=new Rt,G=null,X=new Je(0),Y=0,q=t.width,$=t.height,H=1,K=null,re=null,ge=new Rt(0,0,q,$),Ne=new Rt(0,0,q,$),qe=!1,ot=new Ns,et=!1,he=!1,ce=new Dt,be=new j,De=new Rt,Ce={background:null,fog:null,environment:null,overrideMaterial:null,isScene:!0},me=!1;function Pe(){return F===null?H:1}let W=n;function at(k,Q){return t.getContext(k,Q)}try{let k={alpha:!0,depth:r,stencil:o,antialias:l,premultipliedAlpha:u,preserveDrawingBuffer:h,powerPreference:p,failIfMajorPerformanceCaveat:d};if("setAttribute"in t&&t.setAttribute("data-engine",`three.js r${"180"}`),t.addEventListener("webglcontextlost",Re,!1),t.addEventListener("webglcontextrestored",He,!1),t.addEventListener("webglcontextcreationerror",Me,!1),W===null){let Q="webgl2";if(W=at(Q,k),W===null)throw at(Q)?new Error("Error creating WebGL context with your selected attributes."):new Error("Error creating WebGL context.")}}catch(k){throw console.error("THREE.WebGLRenderer: "+k.message),k}let Ge,je,ze,At,Be,ht,Vt,Ct,V,U,ie,pe,ye,oe,ke,Ae,$e,Ye,Te,Ue,rt,Ze,Fe,ct;function Z(){Ge=new mb(W),Ge.init(),Ze=new qM(W,Ge),je=new cb(W,Ge,e,Ze),ze=new WM(W,Ge),je.reversedDepthBuffer&&m&&ze.buffers.depth.setReversed(!0),At=new vb(W),Be=new IM,ht=new XM(W,Ge,ze,Be,je,Ze,At),Vt=new hb(M),Ct=new pb(M),V=new wx(W),Fe=new ob(W,V),U=new gb(W,V,At,Fe),ie=new xb(W,U,V,At),Te=new yb(W,je,ht),Ae=new lb(Be),pe=new PM(M,Vt,Ct,Ge,je,Fe,Ae),ye=new JM(M,Be),oe=new FM,ke=new BM(Ge),Ye=new sb(M,Vt,Ct,ze,ie,g,u),$e=new HM(M,ie,je),ct=new jM(W,At,je,ze),Ue=new ab(W,Ge,At),rt=new _b(W,Ge,At),At.programs=pe.programs,M.capabilities=je,M.extensions=Ge,M.properties=Be,M.renderLists=oe,M.shadowMap=$e,M.state=ze,M.info=At}Z();let Ee=new Wu(M,W);this.xr=Ee,this.getContext=function(){return W},this.getContextAttributes=function(){return W.getContextAttributes()},this.forceContextLoss=function(){let k=Ge.get("WEBGL_lose_context");k&&k.loseContext()},this.forceContextRestore=function(){let k=Ge.get("WEBGL_lose_context");k&&k.restoreContext()},this.getPixelRatio=function(){return H},this.setPixelRatio=function(k){k!==void 0&&(H=k,this.setSize(q,$,!1))},this.getSize=function(k){return k.set(q,$)},this.setSize=function(k,Q,ae=!0){if(Ee.isPresenting){console.warn("THREE.WebGLRenderer: Can't change size while VR device is presenting.");return}q=k,$=Q,t.width=Math.floor(k*H),t.height=Math.floor(Q*H),ae===!0&&(t.style.width=k+"px",t.style.height=Q+"px"),this.setViewport(0,0,k,Q)},this.getDrawingBufferSize=function(k){return k.set(q*H,$*H).floor()},this.setDrawingBufferSize=function(k,Q,ae){q=k,$=Q,H=ae,t.width=Math.floor(k*ae),t.height=Math.floor(Q*ae),this.setViewport(0,0,k,Q)},this.getCurrentViewport=function(k){return k.copy(B)},this.getViewport=function(k){return k.copy(ge)},this.setViewport=function(k,Q,ae,te){k.isVector4?ge.set(k.x,k.y,k.z,k.w):ge.set(k,Q,ae,te),ze.viewport(B.copy(ge).multiplyScalar(H).round())},this.getScissor=function(k){return k.copy(Ne)},this.setScissor=function(k,Q,ae,te){k.isVector4?Ne.set(k.x,k.y,k.z,k.w):Ne.set(k,Q,ae,te),ze.scissor(N.copy(Ne).multiplyScalar(H).round())},this.getScissorTest=function(){return qe},this.setScissorTest=function(k){ze.setScissorTest(qe=k)},this.setOpaqueSort=function(k){K=k},this.setTransparentSort=function(k){re=k},this.getClearColor=function(k){return k.copy(Ye.getClearColor())},this.setClearColor=function(){Ye.setClearColor(...arguments)},this.getClearAlpha=function(){return Ye.getClearAlpha()},this.setClearAlpha=function(){Ye.setClearAlpha(...arguments)},this.clear=function(k=!0,Q=!0,ae=!0){let te=0;if(k){let ee=!1;if(F!==null){let we=F.texture.format;ee=we===$c||we===qc||we===Xc}if(ee){let we=F.texture.type,Ie=we===fi||we===Sr||we===ks||we===zs||we===Hc||we===Gc,We=Ye.getClearColor(),Oe=Ye.getClearAlpha(),nt=We.r,it=We.g,Ke=We.b;Ie?(x[0]=nt,x[1]=it,x[2]=Ke,x[3]=Oe,W.clearBufferuiv(W.COLOR,0,x)):(b[0]=nt,b[1]=it,b[2]=Ke,b[3]=Oe,W.clearBufferiv(W.COLOR,0,b))}else te|=W.COLOR_BUFFER_BIT}Q&&(te|=W.DEPTH_BUFFER_BIT),ae&&(te|=W.STENCIL_BUFFER_BIT,this.state.buffers.stencil.setMask(4294967295)),W.clear(te)},this.clearColor=function(){this.clear(!0,!1,!1)},this.clearDepth=function(){this.clear(!1,!0,!1)},this.clearStencil=function(){this.clear(!1,!1,!0)},this.dispose=function(){t.removeEventListener("webglcontextlost",Re,!1),t.removeEventListener("webglcontextrestored",He,!1),t.removeEventListener("webglcontextcreationerror",Me,!1),Ye.dispose(),oe.dispose(),ke.dispose(),Be.dispose(),Vt.dispose(),Ct.dispose(),ie.dispose(),Fe.dispose(),ct.dispose(),pe.dispose(),Ee.dispose(),Ee.removeEventListener("sessionstart",Kt),Ee.removeEventListener("sessionend",Hn),Oi.stop()};function Re(k){k.preventDefault(),console.log("THREE.WebGLRenderer: Context Lost."),P=!0}function He(){console.log("THREE.WebGLRenderer: Context Restored."),P=!1;let k=At.autoReset,Q=$e.enabled,ae=$e.autoUpdate,te=$e.needsUpdate,ee=$e.type;Z(),At.autoReset=k,$e.enabled=Q,$e.autoUpdate=ae,$e.needsUpdate=te,$e.type=ee}function Me(k){console.error("THREE.WebGLRenderer: A WebGL context could not be created. Reason: ",k.statusMessage)}function _e(k){let Q=k.target;Q.removeEventListener("dispose",_e),Ve(Q)}function Ve(k){se(k),Be.remove(k)}function se(k){let Q=Be.get(k).programs;Q!==void 0&&(Q.forEach(function(ae){pe.releaseProgram(ae)}),k.isShaderMaterial&&pe.releaseShaderCache(k))}this.renderBufferDirect=function(k,Q,ae,te,ee,we){Q===null&&(Q=Ce);let Ie=ee.isMesh&&ee.matrixWorld.determinant()<0,We=Js(k,Q,ae,te,ee);ze.setMaterial(te,Ie);let Oe=ae.index,nt=1;if(te.wireframe===!0){if(Oe=U.getWireframeAttribute(ae),Oe===void 0)return;nt=2}let it=ae.drawRange,Ke=ae.attributes.position,st=it.start*nt,Mt=(it.start+it.count)*nt;we!==null&&(st=Math.max(st,we.start*nt),Mt=Math.min(Mt,(we.start+we.count)*nt)),Oe!==null?(st=Math.max(st,0),Mt=Math.min(Mt,Oe.count)):Ke!=null&&(st=Math.max(st,0),Mt=Math.min(Mt,Ke.count));let Xe=Mt-st;if(Xe<0||Xe===1/0)return;Fe.setup(ee,te,We,ae,Oe);let Ft,Et=Ue;if(Oe!==null&&(Ft=V.get(Oe),Et=rt,Et.setIndex(Ft)),ee.isMesh)te.wireframe===!0?(ze.setLineWidth(te.wireframeLinewidth*Pe()),Et.setMode(W.LINES)):Et.setMode(W.TRIANGLES);else if(ee.isLine){let tt=te.linewidth;tt===void 0&&(tt=1),ze.setLineWidth(tt*Pe()),ee.isLineSegments?Et.setMode(W.LINES):ee.isLineLoop?Et.setMode(W.LINE_LOOP):Et.setMode(W.LINE_STRIP)}else ee.isPoints?Et.setMode(W.POINTS):ee.isSprite&&Et.setMode(W.TRIANGLES);if(ee.isBatchedMesh)if(ee._multiDrawInstances!==null)Ds("THREE.WebGLRenderer: renderMultiDrawInstances has been deprecated and will be removed in r184. Append to renderMultiDraw arguments and use indirection."),Et.renderMultiDrawInstances(ee._multiDrawStarts,ee._multiDrawCounts,ee._multiDrawCount,ee._multiDrawInstances);else if(Ge.get("WEBGL_multi_draw"))Et.renderMultiDraw(ee._multiDrawStarts,ee._multiDrawCounts,ee._multiDrawCount);else{let tt=ee._multiDrawStarts,Lt=ee._multiDrawCounts,St=ee._multiDrawCount,ln=Oe?V.get(Oe).bytesPerElement:1,sr=Be.get(te).currentProgram.getUniforms();for(let Qt=0;Qt<St;Qt++)sr.setValue(W,"_gl_DrawID",Qt),Et.render(tt[Qt]/ln,Lt[Qt])}else if(ee.isInstancedMesh)Et.renderInstances(st,Xe,ee.count);else if(ae.isInstancedBufferGeometry){let tt=ae._maxInstanceCount!==void 0?ae._maxInstanceCount:1/0,Lt=Math.min(ae.instanceCount,tt);Et.renderInstances(st,Xe,Lt)}else Et.render(st,Xe)};function ue(k,Q,ae){k.transparent===!0&&k.side===bn&&k.forceSinglePass===!1?(k.side=cn,k.needsUpdate=!0,ns(k,Q,ae),k.side=ci,k.needsUpdate=!0,ns(k,Q,ae),k.side=bn):ns(k,Q,ae)}this.compile=function(k,Q,ae=null){ae===null&&(ae=k),v=ke.get(ae),v.init(Q),E.push(v),ae.traverseVisible(function(ee){ee.isLight&&ee.layers.test(Q.layers)&&(v.pushLight(ee),ee.castShadow&&v.pushShadow(ee))}),k!==ae&&k.traverseVisible(function(ee){ee.isLight&&ee.layers.test(Q.layers)&&(v.pushLight(ee),ee.castShadow&&v.pushShadow(ee))}),v.setupLights();let te=new Set;return k.traverse(function(ee){if(!(ee.isMesh||ee.isPoints||ee.isLine||ee.isSprite))return;let we=ee.material;if(we)if(Array.isArray(we))for(let Ie=0;Ie<we.length;Ie++){let We=we[Ie];ue(We,ae,ee),te.add(We)}else ue(we,ae,ee),te.add(we)}),v=E.pop(),te},this.compileAsync=function(k,Q,ae=null){let te=this.compile(k,Q,ae);return new Promise(ee=>{function we(){if(te.forEach(function(Ie){Be.get(Ie).currentProgram.isReady()&&te.delete(Ie)}),te.size===0){ee(k);return}setTimeout(we,10)}Ge.get("KHR_parallel_shader_compile")!==null?we():setTimeout(we,10)})};let pt=null;function Vn(k){pt&&pt(k)}function Kt(){Oi.stop()}function Hn(){Oi.start()}let Oi=new ym;Oi.setAnimationLoop(Vn),typeof self<"u"&&Oi.setContext(self),this.setAnimationLoop=function(k){pt=k,Ee.setAnimationLoop(k),k===null?Oi.stop():Oi.start()},Ee.addEventListener("sessionstart",Kt),Ee.addEventListener("sessionend",Hn),this.render=function(k,Q){if(Q!==void 0&&Q.isCamera!==!0){console.error("THREE.WebGLRenderer.render: camera is not an instance of THREE.Camera.");return}if(P===!0)return;if(k.matrixWorldAutoUpdate===!0&&k.updateMatrixWorld(),Q.parent===null&&Q.matrixWorldAutoUpdate===!0&&Q.updateMatrixWorld(),Ee.enabled===!0&&Ee.isPresenting===!0&&(Ee.cameraAutoUpdate===!0&&Ee.updateCamera(Q),Q=Ee.getCamera()),k.isScene===!0&&k.onBeforeRender(M,k,Q,F),v=ke.get(k,E.length),v.init(Q),E.push(v),ce.multiplyMatrices(Q.projectionMatrix,Q.matrixWorldInverse),ot.setFromProjectionMatrix(ce,oi,Q.reversedDepth),he=this.localClippingEnabled,et=Ae.init(this.clippingPlanes,he),y=oe.get(k,T.length),y.init(),T.push(y),Ee.enabled===!0&&Ee.isPresenting===!0){let we=M.xr.getDepthSensingMesh();we!==null&&In(we,Q,-1/0,M.sortObjects)}In(k,Q,0,M.sortObjects),y.finish(),M.sortObjects===!0&&y.sort(K,re),me=Ee.enabled===!1||Ee.isPresenting===!1||Ee.hasDepthSensing()===!1,me&&Ye.addToRenderList(y,k),this.info.render.frame++,et===!0&&Ae.beginShadows();let ae=v.state.shadowsArray;$e.render(ae,k,Q),et===!0&&Ae.endShadows(),this.info.autoReset===!0&&this.info.reset();let te=y.opaque,ee=y.transmissive;if(v.setupLights(),Q.isArrayCamera){let we=Q.cameras;if(ee.length>0)for(let Ie=0,We=we.length;Ie<We;Ie++){let Oe=we[Ie];ia(te,ee,k,Oe)}me&&Ye.render(k);for(let Ie=0,We=we.length;Ie<We;Ie++){let Oe=we[Ie];wr(y,k,Oe,Oe.viewport)}}else ee.length>0&&ia(te,ee,k,Q),me&&Ye.render(k),wr(y,k,Q);F!==null&&O===0&&(ht.updateMultisampleRenderTarget(F),ht.updateRenderTargetMipmap(F)),k.isScene===!0&&k.onAfterRender(M,k,Q),Fe.resetDefaultState(),R=-1,A=null,E.pop(),E.length>0?(v=E[E.length-1],et===!0&&Ae.setGlobalState(M.clippingPlanes,v.state.camera)):v=null,T.pop(),T.length>0?y=T[T.length-1]:y=null};function In(k,Q,ae,te){if(k.visible===!1)return;if(k.layers.test(Q.layers)){if(k.isGroup)ae=k.renderOrder;else if(k.isLOD)k.autoUpdate===!0&&k.update(Q);else if(k.isLight)v.pushLight(k),k.castShadow&&v.pushShadow(k);else if(k.isSprite){if(!k.frustumCulled||ot.intersectsSprite(k)){te&&De.setFromMatrixPosition(k.matrixWorld).applyMatrix4(ce);let Ie=ie.update(k),We=k.material;We.visible&&y.push(k,Ie,We,ae,De.z,null)}}else if((k.isMesh||k.isLine||k.isPoints)&&(!k.frustumCulled||ot.intersectsObject(k))){let Ie=ie.update(k),We=k.material;if(te&&(k.boundingSphere!==void 0?(k.boundingSphere===null&&k.computeBoundingSphere(),De.copy(k.boundingSphere.center)):(Ie.boundingSphere===null&&Ie.computeBoundingSphere(),De.copy(Ie.boundingSphere.center)),De.applyMatrix4(k.matrixWorld).applyMatrix4(ce)),Array.isArray(We)){let Oe=Ie.groups;for(let nt=0,it=Oe.length;nt<it;nt++){let Ke=Oe[nt],st=We[Ke.materialIndex];st&&st.visible&&y.push(k,Ie,st,ae,De.z,Ke)}}else We.visible&&y.push(k,Ie,We,ae,De.z,null)}}let we=k.children;for(let Ie=0,We=we.length;Ie<We;Ie++)In(we[Ie],Q,ae,te)}function wr(k,Q,ae,te){let ee=k.opaque,we=k.transmissive,Ie=k.transparent;v.setupLightsView(ae),et===!0&&Ae.setGlobalState(M.clippingPlanes,ae),te&&ze.viewport(B.copy(te)),ee.length>0&&ts(ee,Q,ae),we.length>0&&ts(we,Q,ae),Ie.length>0&&ts(Ie,Q,ae),ze.buffers.depth.setTest(!0),ze.buffers.depth.setMask(!0),ze.buffers.color.setMask(!0),ze.setPolygonOffset(!1)}function ia(k,Q,ae,te){if((ae.isScene===!0?ae.overrideMaterial:null)!==null)return;v.state.transmissionRenderTarget[te.id]===void 0&&(v.state.transmissionRenderTarget[te.id]=new Pi(1,1,{generateMipmaps:!0,type:Ge.has("EXT_color_buffer_half_float")||Ge.has("EXT_color_buffer_float")?Bs:fi,minFilter:Li,samples:4,stencilBuffer:o,resolveDepthBuffer:!1,resolveStencilBuffer:!1,colorSpace:bt.workingColorSpace}));let we=v.state.transmissionRenderTarget[te.id],Ie=te.viewport||B;we.setSize(Ie.z*M.transmissionResolutionScale,Ie.w*M.transmissionResolutionScale);let We=M.getRenderTarget(),Oe=M.getActiveCubeFace(),nt=M.getActiveMipmapLevel();M.setRenderTarget(we),M.getClearColor(X),Y=M.getClearAlpha(),Y<1&&M.setClearColor(16777215,.5),M.clear(),me&&Ye.render(ae);let it=M.toneMapping;M.toneMapping=er;let Ke=te.viewport;if(te.viewport!==void 0&&(te.viewport=void 0),v.setupLightsView(te),et===!0&&Ae.setGlobalState(M.clippingPlanes,te),ts(k,ae,te),ht.updateMultisampleRenderTarget(we),ht.updateRenderTargetMipmap(we),Ge.has("WEBGL_multisampled_render_to_texture")===!1){let st=!1;for(let Mt=0,Xe=Q.length;Mt<Xe;Mt++){let Ft=Q[Mt],Et=Ft.object,tt=Ft.geometry,Lt=Ft.material,St=Ft.group;if(Lt.side===bn&&Et.layers.test(te.layers)){let ln=Lt.side;Lt.side=cn,Lt.needsUpdate=!0,Gn(Et,ae,te,tt,Lt,St),Lt.side=ln,Lt.needsUpdate=!0,st=!0}}st===!0&&(ht.updateMultisampleRenderTarget(we),ht.updateRenderTargetMipmap(we))}M.setRenderTarget(We,Oe,nt),M.setClearColor(X,Y),Ke!==void 0&&(te.viewport=Ke),M.toneMapping=it}function ts(k,Q,ae){let te=Q.isScene===!0?Q.overrideMaterial:null;for(let ee=0,we=k.length;ee<we;ee++){let Ie=k[ee],We=Ie.object,Oe=Ie.geometry,nt=Ie.group,it=Ie.material;it.allowOverride===!0&&te!==null&&(it=te),We.layers.test(ae.layers)&&Gn(We,Q,ae,Oe,it,nt)}}function Gn(k,Q,ae,te,ee,we){k.onBeforeRender(M,Q,ae,te,ee,we),k.modelViewMatrix.multiplyMatrices(ae.matrixWorldInverse,k.matrixWorld),k.normalMatrix.getNormalMatrix(k.modelViewMatrix),ee.onBeforeRender(M,Q,ae,te,k,we),ee.transparent===!0&&ee.side===bn&&ee.forceSinglePass===!1?(ee.side=cn,ee.needsUpdate=!0,M.renderBufferDirect(ae,Q,te,ee,k,we),ee.side=ci,ee.needsUpdate=!0,M.renderBufferDirect(ae,Q,te,ee,k,we),ee.side=bn):M.renderBufferDirect(ae,Q,te,ee,k,we),k.onAfterRender(M,Q,ae,te,ee,we)}function ns(k,Q,ae){Q.isScene!==!0&&(Q=Ce);let te=Be.get(k),ee=v.state.lights,we=v.state.shadowsArray,Ie=ee.state.version,We=pe.getParameters(k,ee.state,we,Q,ae),Oe=pe.getProgramCacheKey(We),nt=te.programs;te.environment=k.isMeshStandardMaterial?Q.environment:null,te.fog=Q.fog,te.envMap=(k.isMeshStandardMaterial?Ct:Vt).get(k.envMap||te.environment),te.envMapRotation=te.environment!==null&&k.envMap===null?Q.environmentRotation:k.envMapRotation,nt===void 0&&(k.addEventListener("dispose",_e),nt=new Map,te.programs=nt);let it=nt.get(Oe);if(it!==void 0){if(te.currentProgram===it&&te.lightsStateVersion===Ie)return Tr(k,We),it}else We.uniforms=pe.getUniforms(k),k.onBeforeCompile(We,M),it=pe.acquireProgram(We,Oe),nt.set(Oe,it),te.uniforms=We.uniforms;let Ke=te.uniforms;return(!k.isShaderMaterial&&!k.isRawShaderMaterial||k.clipping===!0)&&(Ke.clippingPlanes=Ae.uniform),Tr(k,We),te.needsLights=Ol(k),te.lightsStateVersion=Ie,te.needsLights&&(Ke.ambientLightColor.value=ee.state.ambient,Ke.lightProbe.value=ee.state.probe,Ke.directionalLights.value=ee.state.directional,Ke.directionalLightShadows.value=ee.state.directionalShadow,Ke.spotLights.value=ee.state.spot,Ke.spotLightShadows.value=ee.state.spotShadow,Ke.rectAreaLights.value=ee.state.rectArea,Ke.ltc_1.value=ee.state.rectAreaLTC1,Ke.ltc_2.value=ee.state.rectAreaLTC2,Ke.pointLights.value=ee.state.point,Ke.pointLightShadows.value=ee.state.pointShadow,Ke.hemisphereLights.value=ee.state.hemi,Ke.directionalShadowMap.value=ee.state.directionalShadowMap,Ke.directionalShadowMatrix.value=ee.state.directionalShadowMatrix,Ke.spotShadowMap.value=ee.state.spotShadowMap,Ke.spotLightMatrix.value=ee.state.spotLightMatrix,Ke.spotLightMap.value=ee.state.spotLightMap,Ke.pointShadowMap.value=ee.state.pointShadowMap,Ke.pointShadowMatrix.value=ee.state.pointShadowMatrix),te.currentProgram=it,te.uniformsList=null,it}function Er(k){if(k.uniformsList===null){let Q=k.currentProgram.getUniforms();k.uniformsList=Ws.seqWithValue(Q.seq,k.uniforms)}return k.uniformsList}function Tr(k,Q){let ae=Be.get(k);ae.outputColorSpace=Q.outputColorSpace,ae.batching=Q.batching,ae.batchingColor=Q.batchingColor,ae.instancing=Q.instancing,ae.instancingColor=Q.instancingColor,ae.instancingMorph=Q.instancingMorph,ae.skinning=Q.skinning,ae.morphTargets=Q.morphTargets,ae.morphNormals=Q.morphNormals,ae.morphColors=Q.morphColors,ae.morphTargetsCount=Q.morphTargetsCount,ae.numClippingPlanes=Q.numClippingPlanes,ae.numIntersection=Q.numClipIntersection,ae.vertexAlphas=Q.vertexAlphas,ae.vertexTangents=Q.vertexTangents,ae.toneMapping=Q.toneMapping}function Js(k,Q,ae,te,ee){Q.isScene!==!0&&(Q=Ce),ht.resetTextureUnits();let we=Q.fog,Ie=te.isMeshStandardMaterial?Q.environment:null,We=F===null?M.outputColorSpace:F.isXRRenderTarget===!0?F.texture.colorSpace:Gr,Oe=(te.isMeshStandardMaterial?Ct:Vt).get(te.envMap||Ie),nt=te.vertexColors===!0&&!!ae.attributes.color&&ae.attributes.color.itemSize===4,it=!!ae.attributes.tangent&&(!!te.normalMap||te.anisotropy>0),Ke=!!ae.morphAttributes.position,st=!!ae.morphAttributes.normal,Mt=!!ae.morphAttributes.color,Xe=er;te.toneMapped&&(F===null||F.isXRRenderTarget===!0)&&(Xe=M.toneMapping);let Ft=ae.morphAttributes.position||ae.morphAttributes.normal||ae.morphAttributes.color,Et=Ft!==void 0?Ft.length:0,tt=Be.get(te),Lt=v.state.lights;if(et===!0&&(he===!0||k!==A)){let en=k===A&&te.id===R;Ae.setState(te,k,en)}let St=!1;te.version===tt.__version?(tt.needsLights&&tt.lightsStateVersion!==Lt.state.version||tt.outputColorSpace!==We||ee.isBatchedMesh&&tt.batching===!1||!ee.isBatchedMesh&&tt.batching===!0||ee.isBatchedMesh&&tt.batchingColor===!0&&ee.colorTexture===null||ee.isBatchedMesh&&tt.batchingColor===!1&&ee.colorTexture!==null||ee.isInstancedMesh&&tt.instancing===!1||!ee.isInstancedMesh&&tt.instancing===!0||ee.isSkinnedMesh&&tt.skinning===!1||!ee.isSkinnedMesh&&tt.skinning===!0||ee.isInstancedMesh&&tt.instancingColor===!0&&ee.instanceColor===null||ee.isInstancedMesh&&tt.instancingColor===!1&&ee.instanceColor!==null||ee.isInstancedMesh&&tt.instancingMorph===!0&&ee.morphTexture===null||ee.isInstancedMesh&&tt.instancingMorph===!1&&ee.morphTexture!==null||tt.envMap!==Oe||te.fog===!0&&tt.fog!==we||tt.numClippingPlanes!==void 0&&(tt.numClippingPlanes!==Ae.numPlanes||tt.numIntersection!==Ae.numIntersection)||tt.vertexAlphas!==nt||tt.vertexTangents!==it||tt.morphTargets!==Ke||tt.morphNormals!==st||tt.morphColors!==Mt||tt.toneMapping!==Xe||tt.morphTargetsCount!==Et)&&(St=!0):(St=!0,tt.__version=te.version);let ln=tt.currentProgram;St===!0&&(ln=ns(te,Q,ee));let sr=!1,Qt=!1,Ar=!1,Ut=ln.getUniforms(),I=tt.uniforms;if(ze.useProgram(ln.program)&&(sr=!0,Qt=!0,Ar=!0),te.id!==R&&(R=te.id,Qt=!0),sr||A!==k){ze.buffers.depth.getReversed()&&k.reversedDepth!==!0&&(k._reversedDepth=!0,k.updateProjectionMatrix()),Ut.setValue(W,"projectionMatrix",k.projectionMatrix),Ut.setValue(W,"viewMatrix",k.matrixWorldInverse);let Wt=Ut.map.cameraPosition;Wt!==void 0&&Wt.setValue(W,be.setFromMatrixPosition(k.matrixWorld)),je.logarithmicDepthBuffer&&Ut.setValue(W,"logDepthBufFC",2/(Math.log(k.far+1)/Math.LN2)),(te.isMeshPhongMaterial||te.isMeshToonMaterial||te.isMeshLambertMaterial||te.isMeshBasicMaterial||te.isMeshStandardMaterial||te.isShaderMaterial)&&Ut.setValue(W,"isOrthographic",k.isOrthographicCamera===!0),A!==k&&(A=k,Qt=!0,Ar=!0)}if(ee.isSkinnedMesh){Ut.setOptional(W,ee,"bindMatrix"),Ut.setOptional(W,ee,"bindMatrixInverse");let en=ee.skeleton;en&&(en.boneTexture===null&&en.computeBoneTexture(),Ut.setValue(W,"boneTexture",en.boneTexture,ht))}ee.isBatchedMesh&&(Ut.setOptional(W,ee,"batchingTexture"),Ut.setValue(W,"batchingTexture",ee._matricesTexture,ht),Ut.setOptional(W,ee,"batchingIdTexture"),Ut.setValue(W,"batchingIdTexture",ee._indirectTexture,ht),Ut.setOptional(W,ee,"batchingColorTexture"),ee._colorsTexture!==null&&Ut.setValue(W,"batchingColorTexture",ee._colorsTexture,ht));let _t=ae.morphAttributes;if((_t.position!==void 0||_t.normal!==void 0||_t.color!==void 0)&&Te.update(ee,ae,ln),(Qt||tt.receiveShadow!==ee.receiveShadow)&&(tt.receiveShadow=ee.receiveShadow,Ut.setValue(W,"receiveShadow",ee.receiveShadow)),te.isMeshGouraudMaterial&&te.envMap!==null&&(I.envMap.value=Oe,I.flipEnvMap.value=Oe.isCubeTexture&&Oe.isRenderTargetTexture===!1?-1:1),te.isMeshStandardMaterial&&te.envMap===null&&Q.environment!==null&&(I.envMapIntensity.value=Q.environmentIntensity),Qt&&(Ut.setValue(W,"toneMappingExposure",M.toneMappingExposure),tt.needsLights&&Nl(I,Ar),we&&te.fog===!0&&ye.refreshFogUniforms(I,we),ye.refreshMaterialUniforms(I,te,H,$,v.state.transmissionRenderTarget[k.id]),Ws.upload(W,Er(tt),I,ht)),te.isShaderMaterial&&te.uniformsNeedUpdate===!0&&(Ws.upload(W,Er(tt),I,ht),te.uniformsNeedUpdate=!1),te.isSpriteMaterial&&Ut.setValue(W,"center",ee.center),Ut.setValue(W,"modelViewMatrix",ee.modelViewMatrix),Ut.setValue(W,"normalMatrix",ee.normalMatrix),Ut.setValue(W,"modelMatrix",ee.matrixWorld),te.isShaderMaterial||te.isRawShaderMaterial){let en=te.uniformsGroups;for(let Wt=0,mi=en.length;Wt<mi;Wt++){let ki=en[Wt];ct.update(ki,ln),ct.bind(ki,ln)}}return ln}function Nl(k,Q){k.ambientLightColor.needsUpdate=Q,k.lightProbe.needsUpdate=Q,k.directionalLights.needsUpdate=Q,k.directionalLightShadows.needsUpdate=Q,k.pointLights.needsUpdate=Q,k.pointLightShadows.needsUpdate=Q,k.spotLights.needsUpdate=Q,k.spotLightShadows.needsUpdate=Q,k.rectAreaLights.needsUpdate=Q,k.hemisphereLights.needsUpdate=Q}function Ol(k){return k.isMeshLambertMaterial||k.isMeshToonMaterial||k.isMeshPhongMaterial||k.isMeshStandardMaterial||k.isShadowMaterial||k.isShaderMaterial&&k.lights===!0}this.getActiveCubeFace=function(){return C},this.getActiveMipmapLevel=function(){return O},this.getRenderTarget=function(){return F},this.setRenderTargetTextures=function(k,Q,ae){let te=Be.get(k);te.__autoAllocateDepthBuffer=k.resolveDepthBuffer===!1,te.__autoAllocateDepthBuffer===!1&&(te.__useRenderToTexture=!1),Be.get(k.texture).__webglTexture=Q,Be.get(k.depthTexture).__webglTexture=te.__autoAllocateDepthBuffer?void 0:ae,te.__hasExternalTextures=!0},this.setRenderTargetFramebuffer=function(k,Q){let ae=Be.get(k);ae.__webglFramebuffer=Q,ae.__useDefaultFramebuffer=Q===void 0};let kl=W.createFramebuffer();this.setRenderTarget=function(k,Q=0,ae=0){F=k,C=Q,O=ae;let te=!0,ee=null,we=!1,Ie=!1;if(k){let Oe=Be.get(k);if(Oe.__useDefaultFramebuffer!==void 0)ze.bindFramebuffer(W.FRAMEBUFFER,null),te=!1;else if(Oe.__webglFramebuffer===void 0)ht.setupRenderTarget(k);else if(Oe.__hasExternalTextures)ht.rebindTextures(k,Be.get(k.texture).__webglTexture,Be.get(k.depthTexture).__webglTexture);else if(k.depthBuffer){let Ke=k.depthTexture;if(Oe.__boundDepthTexture!==Ke){if(Ke!==null&&Be.has(Ke)&&(k.width!==Ke.image.width||k.height!==Ke.image.height))throw new Error("WebGLRenderTarget: Attached DepthTexture is initialized to the incorrect size.");ht.setupDepthRenderbuffer(k)}}let nt=k.texture;(nt.isData3DTexture||nt.isDataArrayTexture||nt.isCompressedArrayTexture)&&(Ie=!0);let it=Be.get(k).__webglFramebuffer;k.isWebGLCubeRenderTarget?(Array.isArray(it[Q])?ee=it[Q][ae]:ee=it[Q],we=!0):k.samples>0&&ht.useMultisampledRTT(k)===!1?ee=Be.get(k).__webglMultisampledFramebuffer:Array.isArray(it)?ee=it[ae]:ee=it,B.copy(k.viewport),N.copy(k.scissor),G=k.scissorTest}else B.copy(ge).multiplyScalar(H).floor(),N.copy(Ne).multiplyScalar(H).floor(),G=qe;if(ae!==0&&(ee=kl),ze.bindFramebuffer(W.FRAMEBUFFER,ee)&&te&&ze.drawBuffers(k,ee),ze.viewport(B),ze.scissor(N),ze.setScissorTest(G),we){let Oe=Be.get(k.texture);W.framebufferTexture2D(W.FRAMEBUFFER,W.COLOR_ATTACHMENT0,W.TEXTURE_CUBE_MAP_POSITIVE_X+Q,Oe.__webglTexture,ae)}else if(Ie){let Oe=Q;for(let nt=0;nt<k.textures.length;nt++){let it=Be.get(k.textures[nt]);W.framebufferTextureLayer(W.FRAMEBUFFER,W.COLOR_ATTACHMENT0+nt,it.__webglTexture,ae,Oe)}}else if(k!==null&&ae!==0){let Oe=Be.get(k.texture);W.framebufferTexture2D(W.FRAMEBUFFER,W.COLOR_ATTACHMENT0,W.TEXTURE_2D,Oe.__webglTexture,ae)}R=-1},this.readRenderTargetPixels=function(k,Q,ae,te,ee,we,Ie,We=0){if(!(k&&k.isWebGLRenderTarget)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");return}let Oe=Be.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Ie!==void 0&&(Oe=Oe[Ie]),Oe){ze.bindFramebuffer(W.FRAMEBUFFER,Oe);try{let nt=k.textures[We],it=nt.format,Ke=nt.type;if(!je.textureFormatReadable(it)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in RGBA or implementation defined format.");return}if(!je.textureTypeReadable(Ke)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in UnsignedByteType or implementation defined type.");return}Q>=0&&Q<=k.width-te&&ae>=0&&ae<=k.height-ee&&(k.textures.length>1&&W.readBuffer(W.COLOR_ATTACHMENT0+We),W.readPixels(Q,ae,te,ee,Ze.convert(it),Ze.convert(Ke),we))}finally{let nt=F!==null?Be.get(F).__webglFramebuffer:null;ze.bindFramebuffer(W.FRAMEBUFFER,nt)}}},this.readRenderTargetPixelsAsync=async function(k,Q,ae,te,ee,we,Ie,We=0){if(!(k&&k.isWebGLRenderTarget))throw new Error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");let Oe=Be.get(k).__webglFramebuffer;if(k.isWebGLCubeRenderTarget&&Ie!==void 0&&(Oe=Oe[Ie]),Oe)if(Q>=0&&Q<=k.width-te&&ae>=0&&ae<=k.height-ee){ze.bindFramebuffer(W.FRAMEBUFFER,Oe);let nt=k.textures[We],it=nt.format,Ke=nt.type;if(!je.textureFormatReadable(it))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in RGBA or implementation defined format.");if(!je.textureTypeReadable(Ke))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in UnsignedByteType or implementation defined type.");let st=W.createBuffer();W.bindBuffer(W.PIXEL_PACK_BUFFER,st),W.bufferData(W.PIXEL_PACK_BUFFER,we.byteLength,W.STREAM_READ),k.textures.length>1&&W.readBuffer(W.COLOR_ATTACHMENT0+We),W.readPixels(Q,ae,te,ee,Ze.convert(it),Ze.convert(Ke),0);let Mt=F!==null?Be.get(F).__webglFramebuffer:null;ze.bindFramebuffer(W.FRAMEBUFFER,Mt);let Xe=W.fenceSync(W.SYNC_GPU_COMMANDS_COMPLETE,0);return W.flush(),await Xp(W,Xe,4),W.bindBuffer(W.PIXEL_PACK_BUFFER,st),W.getBufferSubData(W.PIXEL_PACK_BUFFER,0,we),W.deleteBuffer(st),W.deleteSync(Xe),we}else throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: requested read bounds are out of range.")},this.copyFramebufferToTexture=function(k,Q=null,ae=0){let te=Math.pow(2,-ae),ee=Math.floor(k.image.width*te),we=Math.floor(k.image.height*te),Ie=Q!==null?Q.x:0,We=Q!==null?Q.y:0;ht.setTexture2D(k,0),W.copyTexSubImage2D(W.TEXTURE_2D,ae,0,0,Ie,We,ee,we),ze.unbindTexture()};let ra=W.createFramebuffer(),Bl=W.createFramebuffer();this.copyTextureToTexture=function(k,Q,ae=null,te=null,ee=0,we=null){we===null&&(ee!==0?(Ds("WebGLRenderer: copyTextureToTexture function signature has changed to support src and dst mipmap levels."),we=ee,ee=0):we=0);let Ie,We,Oe,nt,it,Ke,st,Mt,Xe,Ft=k.isCompressedTexture?k.mipmaps[we]:k.image;if(ae!==null)Ie=ae.max.x-ae.min.x,We=ae.max.y-ae.min.y,Oe=ae.isBox3?ae.max.z-ae.min.z:1,nt=ae.min.x,it=ae.min.y,Ke=ae.isBox3?ae.min.z:0;else{let _t=Math.pow(2,-ee);Ie=Math.floor(Ft.width*_t),We=Math.floor(Ft.height*_t),k.isDataArrayTexture?Oe=Ft.depth:k.isData3DTexture?Oe=Math.floor(Ft.depth*_t):Oe=1,nt=0,it=0,Ke=0}te!==null?(st=te.x,Mt=te.y,Xe=te.z):(st=0,Mt=0,Xe=0);let Et=Ze.convert(Q.format),tt=Ze.convert(Q.type),Lt;Q.isData3DTexture?(ht.setTexture3D(Q,0),Lt=W.TEXTURE_3D):Q.isDataArrayTexture||Q.isCompressedArrayTexture?(ht.setTexture2DArray(Q,0),Lt=W.TEXTURE_2D_ARRAY):(ht.setTexture2D(Q,0),Lt=W.TEXTURE_2D),W.pixelStorei(W.UNPACK_FLIP_Y_WEBGL,Q.flipY),W.pixelStorei(W.UNPACK_PREMULTIPLY_ALPHA_WEBGL,Q.premultiplyAlpha),W.pixelStorei(W.UNPACK_ALIGNMENT,Q.unpackAlignment);let St=W.getParameter(W.UNPACK_ROW_LENGTH),ln=W.getParameter(W.UNPACK_IMAGE_HEIGHT),sr=W.getParameter(W.UNPACK_SKIP_PIXELS),Qt=W.getParameter(W.UNPACK_SKIP_ROWS),Ar=W.getParameter(W.UNPACK_SKIP_IMAGES);W.pixelStorei(W.UNPACK_ROW_LENGTH,Ft.width),W.pixelStorei(W.UNPACK_IMAGE_HEIGHT,Ft.height),W.pixelStorei(W.UNPACK_SKIP_PIXELS,nt),W.pixelStorei(W.UNPACK_SKIP_ROWS,it),W.pixelStorei(W.UNPACK_SKIP_IMAGES,Ke);let Ut=k.isDataArrayTexture||k.isData3DTexture,I=Q.isDataArrayTexture||Q.isData3DTexture;if(k.isDepthTexture){let _t=Be.get(k),en=Be.get(Q),Wt=Be.get(_t.__renderTarget),mi=Be.get(en.__renderTarget);ze.bindFramebuffer(W.READ_FRAMEBUFFER,Wt.__webglFramebuffer),ze.bindFramebuffer(W.DRAW_FRAMEBUFFER,mi.__webglFramebuffer);for(let ki=0;ki<Oe;ki++)Ut&&(W.framebufferTextureLayer(W.READ_FRAMEBUFFER,W.COLOR_ATTACHMENT0,Be.get(k).__webglTexture,ee,Ke+ki),W.framebufferTextureLayer(W.DRAW_FRAMEBUFFER,W.COLOR_ATTACHMENT0,Be.get(Q).__webglTexture,we,Xe+ki)),W.blitFramebuffer(nt,it,Ie,We,st,Mt,Ie,We,W.DEPTH_BUFFER_BIT,W.NEAREST);ze.bindFramebuffer(W.READ_FRAMEBUFFER,null),ze.bindFramebuffer(W.DRAW_FRAMEBUFFER,null)}else if(ee!==0||k.isRenderTargetTexture||Be.has(k)){let _t=Be.get(k),en=Be.get(Q);ze.bindFramebuffer(W.READ_FRAMEBUFFER,ra),ze.bindFramebuffer(W.DRAW_FRAMEBUFFER,Bl);for(let Wt=0;Wt<Oe;Wt++)Ut?W.framebufferTextureLayer(W.READ_FRAMEBUFFER,W.COLOR_ATTACHMENT0,_t.__webglTexture,ee,Ke+Wt):W.framebufferTexture2D(W.READ_FRAMEBUFFER,W.COLOR_ATTACHMENT0,W.TEXTURE_2D,_t.__webglTexture,ee),I?W.framebufferTextureLayer(W.DRAW_FRAMEBUFFER,W.COLOR_ATTACHMENT0,en.__webglTexture,we,Xe+Wt):W.framebufferTexture2D(W.DRAW_FRAMEBUFFER,W.COLOR_ATTACHMENT0,W.TEXTURE_2D,en.__webglTexture,we),ee!==0?W.blitFramebuffer(nt,it,Ie,We,st,Mt,Ie,We,W.COLOR_BUFFER_BIT,W.NEAREST):I?W.copyTexSubImage3D(Lt,we,st,Mt,Xe+Wt,nt,it,Ie,We):W.copyTexSubImage2D(Lt,we,st,Mt,nt,it,Ie,We);ze.bindFramebuffer(W.READ_FRAMEBUFFER,null),ze.bindFramebuffer(W.DRAW_FRAMEBUFFER,null)}else I?k.isDataTexture||k.isData3DTexture?W.texSubImage3D(Lt,we,st,Mt,Xe,Ie,We,Oe,Et,tt,Ft.data):Q.isCompressedArrayTexture?W.compressedTexSubImage3D(Lt,we,st,Mt,Xe,Ie,We,Oe,Et,Ft.data):W.texSubImage3D(Lt,we,st,Mt,Xe,Ie,We,Oe,Et,tt,Ft):k.isDataTexture?W.texSubImage2D(W.TEXTURE_2D,we,st,Mt,Ie,We,Et,tt,Ft.data):k.isCompressedTexture?W.compressedTexSubImage2D(W.TEXTURE_2D,we,st,Mt,Ft.width,Ft.height,Et,Ft.data):W.texSubImage2D(W.TEXTURE_2D,we,st,Mt,Ie,We,Et,tt,Ft);W.pixelStorei(W.UNPACK_ROW_LENGTH,St),W.pixelStorei(W.UNPACK_IMAGE_HEIGHT,ln),W.pixelStorei(W.UNPACK_SKIP_PIXELS,sr),W.pixelStorei(W.UNPACK_SKIP_ROWS,Qt),W.pixelStorei(W.UNPACK_SKIP_IMAGES,Ar),we===0&&Q.generateMipmaps&&W.generateMipmap(Lt),ze.unbindTexture()},this.initRenderTarget=function(k){Be.get(k).__webglFramebuffer===void 0&&ht.setupRenderTarget(k)},this.initTexture=function(k){k.isCubeTexture?ht.setTextureCube(k,0):k.isData3DTexture?ht.setTexture3D(k,0):k.isDataArrayTexture||k.isCompressedArrayTexture?ht.setTexture2DArray(k,0):ht.setTexture2D(k,0),ze.unbindTexture()},this.resetState=function(){C=0,O=0,F=null,ze.reset(),Fe.reset()},typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}get coordinateSystem(){return oi}get outputColorSpace(){return this._outputColorSpace}set outputColorSpace(e){this._outputColorSpace=e;let t=this.getContext();t.drawingBufferColorSpace=bt._getDrawingBufferColorSpace(e),t.unpackColorSpace=bt._getUnpackColorSpace()}};var{sin:br,cos:Mr,min:KM,max:QM,abs:wm,sign:ew}=Math,tw=(i,e,t,n,r,o,c)=>({kind:"solid",x:i,y:e,z:t,rx:n,ry:r,h:o,part:c});function ea(i,e,t){if(i==="village")for(let n=-8;n<14;n++)for(let r of[-1,1])t(n*6.73,r*(26+br(n*7)*1.5),0,6.3+Mr(n*3.7),n%3===0?1:0),n%3!==0&&t(n*6.9,r*32.8,0,8.4,3);if(i==="track")for(let n=-10;n<26;n++)t(n*4.1,46.5+.4*br(4*n),0,3.3+.9*Mr(17*n),n%2?0:3);if(["pavers","steps","slalom"].includes(i))for(let n=-8;n<16;n++)for(let r of[-1,1]){let o=n*5.55,c=r*(18+2*br(n));t(o,c,e(o,c),5+1.6*Mr(n),n%2?1:3)}}function qu(i,e,t){if(i==="ridge")for(let n of[-1,1])for(let r=-18;r<=27;r++){let o=r*3.1+1.08*Mr(r*6.53),c=n*(18+4*br(r*134+n));t(o,c,e(o,c),7+2.6*br(7*r+n))}}function $u(i,e,t){if(i==="valley")for(let n of[-1,1])for(let r=-6;r<=11;r++){let o=r*8.8+1.1+br(98*r),c=n*(18+2*Mr(73*r+n));t(o,c,e(o,c)-1,5.9+.9*br(r),4.5,10.5+3.5*Mr(67*r+n)),r%2===0&&t(o,c+n*5,2,4,4,14.5+3.5*Mr(15*r+n))}}function Yu(i,e,t){if(!(i!=="valley"&&i!=="ridge"))for(let n of[-1,1])for(let r=-7;r<=13;r++){let o=r*6.36+1.13*br(17*r+n),c=n*(7.6+.91*Mr(31*r+n));t(o,c,e(o,c),1.44,.91,.32)}}function Zu(i,e){if(i.key==="ridge")for(let t of[-1,1])for(let n=-2;n<=6;n++){let r=n*12,o=t*5.55,c=i.height(r,o);i.obstacles.some(l=>wm(l.x-r)<l.rx&&wm(l.y-o)<l.ry)||e(r,o,c)}}var Ju=33;function Em(i){let{key:e,height:t,obstacles:n}=i,r=[],o=(...u)=>r.push(tw(...u));function c(u,h,p,d){let m=d/5.4;o(u+.23*m,h,p+1.65*m,2.32*m,2.42*m,4.68*m,"canopy")}function l(u,h,p,d){let m=d/5.4;o(u+.23*m,h,p,2.32*m,2.42*m,6.33*m,"grove")}for(let u of n){let{x:h,y:p,z:d,kind:m,h:g}=u,x=ew(p);switch(m){case"tree":c(h,p,d,g);break;case"pine":o(h,p,d+g*.145,g*.246,g*.246,g*.87,"needles");break;case"lamp":e==="crossing"?o(h,p,g-.54,.67,.2,.54,"lamp head"):o(h,p-x*1.05,g-.08,.18,1.11,.66,"lamp arm");break;case"house":o(h,p-x*4.99,d,1.06,.53,3.06,"porch");break;case"rail":{let b=d,y=d;for(let v=-7;v<=7;v++){let T=t(h+v*1.065,p);b=KM(b,T),y=QM(y,T)}u.z=b-.04,u.h=y+.95-u.z;break}case"crag":{u.z=d-2,u.h=g+2;break}}}if(ea(e,t,l),qu(e,t,(u,h,p,d)=>o(u,h,p,d*.246,d*.246,d*1.015,"forest pine")),$u(e,t,(u,h,p,d,m,g)=>o(u,h,p-2,d,m,g+2,"outcrop")),Yu(e,t,(u,h,p,d,m,g)=>o(u,h,p-.32,d,m,g+.32,"scree")),Zu(i,(u,h,p)=>o(u,h,p,.066,.066,.86,"post")),e==="track"){let u=Ju;o(28.5,21.75+u,0,76,4.9,5.01,"grandstand"),o(28.5,21.18+u,4.9,76,5.5,3.62,"stadium roof");for(let h=-10;h<26;h++)h%3||o(h*4.1+.18,10.5+u,0,.39,.72,.99,"hurdle");for(let h=-1;h<=2;h++){let p=h*40+15;o(p,28+u,0,.145,.145,14.2,"tower"),o(p,28+u,13.93,1.63,.2,1.13,"floodlights")}}return n.concat(r)}var{PI:Ys,sin:nr,cos:na,min:ju,max:Ku,floor:ta,abs:qs,exp:nw}=Math,$s=(...i)=>new j(...i),Tm=(...i)=>new Dt(...i);function Qu(i=9837){return()=>(i=Math.imul(i,1664525)+1013904223>>>0,i/4294967296)}function Am(i,e=192){let t=new Uint8Array(e*e*4);for(let r=0;r<t.length;r+=4){let o=229+51*(i()-.5);t[r]=t[r+1]=t[r+2]=o,t[r+3]=255}let n=new Us(t,e,e,Rn);return n.needsUpdate=!0,n.wrapS=n.wrapT=Ps,n.generateMipmaps=!0,n.anisotropy=4,n.magFilter=Bn,n.minFilter=Li,n}function Cm(i,e){let t=Qu(),n=new Je,r=new Jn,o=$s(),c=$s(),l=$s(0,0,1),u=new Map,h=Tm(),p=new Sn,d={box:()=>new _r,rod:()=>new Wr(.5,.5,1,10).rotateX(Ys/2),taper:()=>new Wr(.16,.5,1,7).rotateX(Ys/2),ball:()=>new Bo(.5),crown:()=>new zo(.5,1),cone:()=>new Oo(.5,1,8).rotateX(Ys/2)};function m(P,C,O,F,R,A,B,N,G,X=!0){let Y=P+(X?"":"0");u.has(Y)||u.set(Y,{shape:d[P](),casts:X,items:[]}),typeof G=="number"?r.setFromAxisAngle(l,G):G?.isQuaternion?r.copy(G):G?r.setFromEuler(p.set(...G)):r.identity(),h.compose(c.set(C,O,F),r,o.set(R,A,B)),u.get(Y).items.push([h.clone(),n.set(N).clone()])}function g(){let P=new ui({side:ci});for(let[C,{shape:O,casts:F,items:R}]of u){let A=new Fo(O,P,R.length);R.forEach(([B,N],G)=>{A.setMatrixAt(G,B),A.setColorAt(G,N)}),A.name=C,A.receiveShadow=!0,A.castShadow=F,i.add(A)}u.clear()}function x(...P){m("box",...P)}function b(P,C,O,F,R,A,B,N=!0){m("rod",P,C,O,2*F,2*F,R,A,B,N)}function y(P,C,O,F,R=!0){let A=$s(...C).sub($s(...P)),B=A.length(),N=new Jn().setFromUnitVectors(l,A.normalize());b((P[0]+C[0])/2,(P[1]+C[1])/2,(P[2]+C[2])/2,O,B,F,N,R)}function v(P,C,O,F=5.4,R=0){let A=F/5.4,B=[7508806,7504959,10268226,7576930][R%4],N=new Je(B);b(P,C,O+1.55*A,.15*A,3.1*A,6704441);for(let G=0;G<4;G++){let X=G*Ys*2/3,Y=(G===3?0:.93)*A,q=(2.5+t()*.7)*A,$=P+na(X)*Y,H=C+nr(X)*Y,K=O+(G===3?4.6:3.37+t()*.25)*A;G<3&&y([P,C,O+1.85*A],[$,H,K],.089*A,7821119),m("ball",$,H,K,q,q,q*1.07,N.clone().multiplyScalar(G===3?1.32:.84+G*.12),X)}}let T=[];function E(P,C,O,F,R,A,B=[0,0,0],N="#fff",G="#11404a"){T.push({text:P,x:C,y:O,z:F,w:R,h:A,rotation:B,fg:N,bg:G})}function M(){if(!T.length||typeof document>"u")return;let P=new Map;for(let $ of T){let H=[$.text,$.fg,$.bg].join("|");P.has(H)||P.set(H,P.size),$.i=P.get(H)}let C=8,O=192,F=Math.ceil(P.size/C),R=document.createElement("canvas");R.width=C*O,R.height=F*O;let A=R.getContext("2d"),B=[],N=[],G=[];T.forEach(({text:$,x:H,y:K,z:re,w:ge,h:Ne,rotation:qe,fg:ot,bg:et,i:he},ce)=>{let be=he%C,De=ta(he/C),Ce=Math.round(O*.07);A.fillStyle=et,A.fillRect(be*O,De*O,O,O),A.fillStyle=ot,A.font="bold 130px Arial,sans-serif",A.textAlign="center",A.textBaseline="middle",A.fillText($,O*(be+.5),O*(De+.55),O-2*Ce);let me=Tm().makeRotationFromEuler(new Sn(...qe));for(let[W,at]of[[0,0],[1,0],[1,1],[0,1]]){let Ge=$s((W-.5)*ge,(at-.5)*Ne,0).applyMatrix4(me);B.push(Ge.x+H,Ge.y+K,Ge.z+re),N.push((be+.006+W*.988)/C,1-(De+.994-at*.988)/F)}let Pe=ce*4;G.push(Pe,Pe+1,Pe+2,Pe,Pe+2,Pe+3)});let X=new zt;X.setAttribute("position",new lt(B,3)),X.setAttribute("uv",new lt(N,2)),X.setIndex(G);let Y=new Lo(R);Y.colorSpace=vn,Y.anisotropy=4;let q=new li({map:Y,side:bn,transparent:!0,alphaTest:.2});i.add(new kt(X,q))}return{root:i,key:e,rng:t,instance:m,box:x,rod:b,line:y,tree:v,flush:()=>{g(),M()},sign:E}}function Rm(i,e,t,n){let r=t==="valley",o=t==="ridge",c=r?15917512:o?13952236:14412270;i.background=new Je(c),i.fog=new Io(c,r?.021:o?.012:.017);let l=new Go(16186367,r?14592892:12826782,1.49);l.position.set(0,0,1);let u=new Xo(16773596,2.01),h=globalThis.matchMedia?.("(pointer: coarse)").matches?1024:1536;u.castShadow=!0,u.shadow.mapSize.set(h,h),Object.assign(u.shadow.camera,{left:-14,right:14,top:14,bottom:-14,near:.5,far:48}),u.shadow.camera.updateProjectionMatrix(),u.shadow.bias=-19e-5,u.shadow.normalBias=.012,e.add(u,u.target,l);let p=new ai;e.add(p);let d=new Vo(142,40,24).rotateX(Ys/2),m=[],g=d.attributes.position;for(let b=0;b<g.count;b++){let y=new Je(c).lerp(new Je(r?6526901:6593475),ju(1,Ku(0,g.getZ(b)/75)));m.push(y.r,y.g,y.b)}d.setAttribute("color",new lt(m,3)),p.add(new kt(d,new li({side:cn,fog:!1,vertexColors:!0,depthWrite:!1})));let x=Qu(97);for(let b=0;b<2;b++){let y=[],v=[],T=[],M=82-19*b,P=new Je(r?11434843:o?5798022:5666907);for(let O=0;O<232;O++){let F=O*2*Ys/232,R=M+x()*6,A=(1.6+.45*nr(5*F)+.26*na(9*F)+.21*nr(18*F)+.18*x())*(o?16:r?9:4)*(1-b*.43);for(let B=0;B<4;B++){let N=B===0?-7:B===1?A*.56:B===2?A*.83:A,G=R*(.72+B*.09);y.push(G*na(F),G*nr(F),N);let X=(o&&N>23?new Je(15529462):P.clone()).multiplyScalar(.8+.12*B+x()*.15);v.push(X.r,X.g,X.b)}for(let B=0;B<3;B++){let N=O*4+B,G=(O+1)%232*4+B;T.push(N,G,G+1,N,G+1,N+1)}}let C=new zt;C.setAttribute("position",new lt(y,3)),C.setAttribute("color",new lt(v,3)),C.setIndex(T),p.add(new kt(C,new li({vertexColors:!0,side:bn})))}return{sun:u,horizon:p}}function Pm(i,{key:e,height:t,flat:n}){let r=e==="valley",o=e==="ridge",c=e==="pavers",l=e==="steps",u=Qu(7783),h=new Je(r?14266496:o?9807454:l?12567484:c?11449004:8167777),p=new Je(r?9986883:10129783),d=n?300:180,m=n?96:720,g=n?96:l?8:160,x=new vr(d,d,m,g),b=x.attributes.position,y=[];for(let E=0;E<b.count;E++){let M=b.getX(E),P=g*.5-ta(E/(m+1)),C=n||l?b.getY(E):Math.sign(P)*(qs(P)<=40?qs(P)*.25:10+(qs(P)-40)*2);b.setY(E,C),x.attributes.uv.setY(E,.5+C/d);let O=t(M,C);b.setZ(E,O-(n?.025:0));let F=h.clone(),R=1+.039*nr(.56*M-C)+.04*na(C*1.1+M*.07)+u()*.035;if(r||o){let A=qs(C-1.65*nr(M*.14)),B=.23+.18*nr(.71*M-.46*C)+.12*nr(.83*C+.51*M)+u()*.108;o&&(B+=.36*nw(-.039*C*C)),r&&(B+=Ku(0,ju(.5,(A-4.6)*.06))),F.lerp(p,ju(1,Ku(0,B))),R+=.08*na(.12*M+.34*C)-u()*.085}if(l&&(R=(ta(M*.4+.6)%2===0?.99:.89)+u()*.035),c){let A=ta(C/2),B=M-(A&1?1.5:0),N=ta(B/3);R=.91+.11*nr(N*2.495+A*27.64)+u()*.045,(qs(B-3*N)<.06||qs(C-2*A)<.16)&&(R*=.72)}F.multiplyScalar(R),y.push(F.r,F.g,F.b)}let v=Am(u);v.repeat.set(d/5,d/5),x.setAttribute("color",new lt(y,3)),x.computeVertexNormals();let T=new kt(x,new ui({vertexColors:!0,map:v}));T.receiveShadow=!0,i.root.add(T)}function ir(i,e,t,n,r,o,c,l=4){let u=Am(i.rng,256);u.repeat.set(r/l,o/l);let h=new kt(new vr(r,o),new ui({color:c,map:u}));h.position.set(e,t,n),h.receiveShadow=!0,i.root.add(h)}var{PI:Zs,sin:iw}=Math,Zt=15657436,Pl=2312531,Qr=8688020,Ni=3686211,Rl=4020834,rw=14842416;function Im(i,e){let{box:t,tree:n,sign:r}=i,o=(c,l,u,h,p=Zt,d=.005)=>t(c,l,d,u,h,.002,p,0,!1);ir(i,0,0,0,272,12,11554615);for(let c of[-1,1]){ir(i,0,c*6.9,-.009,272,1.8,12237229);for(let l=-24;l<=48;l++)o(l*2.4,c*6.9,.022,1.76,8947326,-.006);o(0,c*5.93,272,.11,15460825)}for(let c=0;c<=8;c++)o(0,1.31*(c-4),272,.046);for(let c=0;c<8;c++){let l=(c-3.5)*1.31;r(String(8-c),-.68,l,.012,.75,.88,[0,0,-Zs/2],"#fff7e2","rgba(0,0,0,0)");for(let u=-3;u<=10;u++)o(u*10+4,l+.63,.09,.21,(u+c)%3===0?14857534:6268851,.009)}for(let c of[-10,0,.24,50,100])o(c,0,.07,10.52);for(let c=-4;c<=12;c++){let l=c*10;o(l,5.63,1.33,.51,Pl,.009),r(l+" m",l,5.63,.013,1.14,.41,[0,0,0])}ea(e.key,e.height,n),sw(i)}function sw(i){let e=Ju,t=(l,u,...h)=>i.box(l,u+e,...h),n=(l,u,...h)=>i.rod(l,u+e,...h),r=(l,u,h,...p)=>i.sign(l,u,h+e,...p),o=([l,u,h])=>[l,u+e,h],c=(l,u,...h)=>i.line(o(l),o(u),...h);for(let l=-2;l<=5;l++){let u=l*19;t(u,24,1.6,18.9,3.3,3.2,6847613),t(u,17.15,.46,18.95,.42,.96,4875105),t(u,16.92,.74,18.99,.08,.07,14201694);for(let h=0;h<8;h++){let p=17.9+h*.85,d=1.01+h*.49;t(u,p,d-.42,18.9,.91,.88,8557460);for(let m of[-1,1])for(let g=0;g<3;g++){let x=u+m*(1.83+g*2.53),b=[3038308,2578270,3699831,10138285][(g+((l+h)%4===0?2:h))%4];t(x,p,d+.12,2.43,.54,.16,b),t(x,p+.27,d+.32,2.43,.1,.43,b)}}for(let h of[-1,1]){let p=u+h*8.7;n(p,24,4,.13,8,4346457),c([p,23.68,5],[p,18,8.08],.076,Qr),c([p,23.68,5],[p,23.68,7.64],.092,Qr)}t(u,21.2,7.95,18.84,10.8,.22,11646126,[-.067,0,0]),t(u,15.84,8.27,18.9,.16,.39,3166557),t(u,15.78,8.46,18.98,.15,.072,15454088),r(l%2?"OPILIO":"TRACK",u,16.9,.43,3.1,.47,[Zs/2,0,0],"#eff5eb","#27494d")}for(let l=-10;l<26;l++){let u=l*4.1;if(l%3===0){let h=10.5;for(let p of[-1,1])t(u+.19,h+p*.67,.04,.72,.055,.066,Ni),n(u,h+p*.67,.48,.021,.9,Qr);t(u,h,.93,.05,1.43,.11,16053229);for(let p=-1;p<=1;p++)t(u-.002,h+p*.46,.93,.06,.21,.105,Pl)}}for(let l=-1;l<=2;l++){let u=l*40+15;n(u,28,7.1,.14,14.2,Qr);for(let h=0;h<2;h++)for(let p=-2;p<=2;p++)t(u+p*.66,28,14.2+h*.57,.6,.32,.54,5923686),t(u+p*.66,27.82,14.2+h*.57,.5,.03,.42,16248531)}}function ow(i,e){let{x:t,y:n,wall:r,roof:o}=e,c=Math.sign(n),{box:l,rod:u,line:h}=i;l(t,n,1.71,7.4,8.3,3.42,r),l(t,n,.24,7.5,8.4,.52,12102041),l(t,n,3.36,7.56,8.4,.17,Zt);for(let d=0;d<6;d++)l(t,n,3.5+d*.28,7.5-(d+.5)*1.18,8.24,.3,r);for(let d of[-1,1]){l(t+d*1.99,n,4.26,4.51,8.96,.18,o,[0,d*.45,0]),l(t+d*1.99,n-c*4.5,4.25,4.51,.13,.24,Zt,[0,d*.45,0]),l(t+d*3.97,n,3.29,.1,8.96,.13,Zt);for(let m of[-1,1]){let g=t+m*3.71;l(g,n+d*1.98,1.95,.1,1.7,1.53,Zt),l(g+m*.06,n+d*1.98,1.95,.051,1.53,1.33,Rl),l(g+m*.09,n+d*1.98,1.95,.05,.067,1.37,Zt)}}let p=n-c*4.15;l(t,n,5.18,.2,9,.14,o),l(t-2.36,n+2,4.63,.78,.72,2.11,10776408),l(t-2.36,n+2,5.73,.88,.82,.14,Ni);for(let d of[-1,1]){let m=t+d*2.1;l(m,p,1.87,1.89,.15,1.66,Zt),l(m,p-c*.098,1.89,1.69,.08,1.41,Rl),l(m,p-c*.146,1.88,.058,.06,1.45,Zt),l(m,p-c*.151,1.88,1.72,.055,.058,Zt),l(m,p-c*.157,1.04,2,.31,.105,Zt)}l(t,p,1.33,1.26,.25,2.58,Zt),l(t,p-c*.136,1.3,1.09,.08,2.45,4677205),l(t,p-c*.186,1.93,.72,.05,.75,Rl),l(t+.38,p-c*.2,1.16,.05,.065,.12,15186778),l(t,p-c*.52,.127,2,.99,.25,11906720),l(t,p-c*.57,2.87,2.12,1.55,.11,o,[c*.15,0,0]);for(let d of[-1,1])u(t+d*.91,p-c*.98,1.47,.052,2.8,Zt);l(t,p-c*1.8,.002,1.39,2.99,.002,14538953,0,!1)}function aw(i,e){let{x:t,y:n,rx:r,ry:o,h:c,paint:l}=e,{box:u,rod:h}=i,p=Math.sign(n);u(t,n,.57,4.23,1.76,.59,l),u(t-p*.12,n,.86,3.95,1.7,.18,l),u(t,n,1.116,2*r-.34,2*o-.18,.56,Rl),u(t,n,c-.055,2*r,2*o,.11,l);for(let d of[-1,1]){let m=n+d*.785;for(let g of[-1,1]){let x=t+g*1.39;h(x,m,.34,.337,.156,2370093,[Zs/2,0,0]),h(x,m+d*.082,.34,.18,.03,Qr,[Zs/2,0,0]),u(t+g*2.1,n+d*.58,.62,.11,.42,.22,g===p?16314305:12265243),u(t+g*(r-.17),m-d*.095,1.12,.1,.066,.59,l)}u(t-p*.21,m-d*.084,1.12,.105,.06,.56,Ni),u(t-p*1.28,m-d*.084,1.12,.076,.06,.56,l),u(t,m-d*.108,c-.021,2*r-.37,.047,.04,Ni),u(t+p*.8,m+d*.032,.97,.26,.14,.145,l),u(t+d*2.11,n,.39,.114,1.6,.132,Ni)}u(t+p*2.125,n,.61,.065,.73,.16,Ni),u(t+p*2.15,n,.52,.03,.4,.112,Zt)}function cw(i,e){let{x:t,y:n,shirt:r}=e,{instance:o,rod:c,line:l}=i,u=iw(t)>0?12155987:14921089;o("ball",t,n,1.665,.28,.27,.335,u),o("ball",t,n,1.773,.294,.276,.162,4797994),c(t,n,1.47,.073,.21,u),o("ball",t,n,1.176,.364,.51,.715,r);for(let h of[-1,1]){let p=[t,n+h*.1,.96],d=[t+.1*h+.08,n+h*.12,.535],m=[t+.22*h,n+h*.12,.119];l(p,d,.101,Pl),l(d,m,.07,Pl),o("ball",m[0]+.056,m[1],.099,.341,.16,.134,Ni);let g=[t,n+h*.18,1.37],x=[t-.14*h,n+h*.255,1.08],b=[t-.28*h+.1,n+h*.26,.867];l(g,x,.077,r),l(x,b,.052,u),o("ball",...b,.11,.11,.152,u)}}function Dm(i,e){let{box:t,rod:n,line:r,sign:o,tree:c}=i,l=6844275,u=13814719;ir(i,0,0,0,232,12.7,l);for(let p of[-60,-20,20,60])ir(i,p,0,.002,10.5,151,l);let h=(p,d,m,g,x=Zt,b=.009)=>t(p,d,b,m,g,.002,x,0,!1);for(let p=-2;p<=2;p++){let d=p*40;for(let m of[-1,1]){h(d,.103*m,28,.094,15971656),h(d,4*m,28,.084),t(d,m*7.5,.003,29.25,2.14,.004,u,0,!1),t(d,m*6.39,.006,29.34,.218,.005,Zt,0,!1);for(let x=-7;x<=7;x++)h(d+x*2,m*7.5,.019,2.18,11643293,.008);let g=d+m*13.53;h(g-m*.84,-3*m,.27,5.92);for(let x=0;x<10;x++)h(g,-5.42+x*1.2,1.27,.49);h(d+20+.103*m,m*24,.094,32,15971656);for(let x=0;x<9;x++)h(d+20-4.66+x*1.16,m*7.28,.53,1.29)}}for(let p of e.obstacles){let{kind:d,x:m,y:g,h:x}=p;switch(d){case"house":ow(i,p);break;case"car":aw(i,p);break;case"tree":c(m,g,0,x,p.season);break;case"person":cw(i,p);break;case"lamp":n(m,g,x*.5,.089,x,Ni),r([m,g,x],[m,g-Math.sign(g)*1.78,x+.52],.058,Ni),t(m,g-Math.sign(g)*1.78,x+.49,.36,.75,.113,Qr),t(m,g-Math.sign(g)*1.78,x+.42,.33,.72,.03,Zt);break;case"drum":Fm(i,m,g,0,x,1);break}}ea(e.key,e.height,c)}function Fm(i,e,t,n,r,o){let{rod:c}=i;c(e,t,n+r/2,o*.95,r,rw);for(let l of[.27,.59,.85])c(e,t,n+r*l,o*.98,r*.098,Zt);for(let l of[.043,.965])c(e,t,n+r*l,o,r*.07,Ni)}function Lm(i,e){let{box:t,rod:n,tree:r,sign:o,line:c}=i,l=6911865;if(e.key==="slalom"){ir(i,0,0,0,206,18.6,l);for(let u=-20;u<45;u++)t(u*2.5,0,.005,1.3,.055,.002,Zt,0,!1);for(let u of[-1,1])t(0,u*8.39,.005,200,.085,.002,Zt,0,!1)}for(let u of e.obstacles){let{x:h,y:p,z:d,h:m,kind:g}=u;if(g==="pylon")Fm(i,h,p,0,m,.62),o(String(u.id),h,p-.622,1.157,.54,.44,[Zs/2,0,0]);else if(g==="rail"){for(let x=-3;x<=3;x++){let b=h+x*2.13,y=e.height(b,p);n(b,p,y+.4,.082,.83,5135198);for(let v of[.22,.75]){let T=b-1.065,E=b+1.065;c([T,p,e.height(T,p)+v],[E,p,e.height(E,p)+v],.045,Qr)}}o(h+" m",h,p-.09,d+.65,1.25,.55,[Zs/2,0,0])}}if(e.key==="steps")for(let u=0;u<8;u++)for(let h of[6,30,54,78]){let p=u*2.5+h+(h===6||h===54?.62:-.1);t(p,0,e.height(p,0)+.005,.106,17.82,.004,13867331,0,!1)}ea(e.key,e.height,r)}function Il(i,e,t=!1){let{rx:n,ry:r,z:o,x:c,y:l,h:u}=e,{rng:h,root:p}=i,d=new Je(t?13140821:8752007),m=[],g=[];function x(E,M,P,C){m.push(...E,...M,...P);for(let O=0;O<3;O++)g.push(d.r*C,d.g*C,d.b*C)}let b=[[-1,-1],[-.59,-1],[.17,-1],[.91,-1],[1,-1],[1,-.81],[1,.17],[1,.86],[1,1],[.72,1],[-.21,1],[-.83,1],[-1,1],[-1,.68],[-1,-.12],[-1,-.76]],y;for(let[E,M,P]of[[-.5,.04,.52],[.37,.01,.84],[.43,.052,.63],[.48,.017,.62],[.79,.008,.92],[.83,.032,.65],[.89,.009,.78],[1,0,1.02]]){let C=b.map(([O,F])=>{let R=E===1?1:1-M*(.48+h()*1.08);return[n*O*R,r*F*R,u*(E+(E===1?0:.03*(h()-.5)))]});if(y)for(let O=0;O<C.length;O++){let F=(O+1)%C.length,R=P*(.89+h()*.17);x(y[O],y[F],C[F],R),x(y[O],C[F],C[O],R*1.05)}y=C}for(let E=0;E<b.length;E++)x(y[E],y[(E+1)%b.length],[n*.26,-r*.38,u],1.09+h()*.085);let v=new zt;v.setAttribute("position",new lt(m,3)),v.setAttribute("color",new lt(g,3)),v.computeVertexNormals();let T=new kt(v,new ui({vertexColors:!0}));T.position.set(c,l,o),T.name="Stone ledge",T.castShadow=T.receiveShadow=!0,p.add(T)}var{sin:ef,cos:tf,PI:Fl,abs:nf,min:rf,max:Om,pow:sf,floor:Dl,sign:km}=Math,Um=(i,e=.69)=>km(i)*sf(nf(i),e);function lw(i,e){let{rng:t,root:n}=i,r=[],o=[],c=new Je;function l(p,d,m,g,x=1){r.push(...p,...d,...m),c.copy(g).multiplyScalar(x);for(let b=0;b<3;b++)o.push(c.r,c.g,c.b)}function u(p,d,m,g,x,b,y=!1,v={x:p,y:d,z:m,rx:g,ry:x,h:b}){let T=($,H)=>nf($)<.8*H?$:km($)*H*(.8+.2*Math.tanh(5*(nf($)/H-.8))),E=($,H,K)=>[v.x+T($-v.x,v.rx),v.y+T(H-v.y,v.ry),Om(v.z-2,rf(v.z+v.h,K))],M=y?8:11,P=t()*.66-.33,C=tf(P),O=ef(P),F=.25+t()*.26,R=(t()-.5)*.135,A=.51+t()*.21,B=new Je(e?[12943701,13014899,12881769,11428160][Dl(t()*4)]:[8751490,7700349,9997440][Dl(t()*3)]),N=[];for(let $=0;$<M;$++){let H=($+.29*(t()-.5))*2*Fl/M;N.push([Um(tf(H),A)*g*(1+t()*.15),Um(ef(H),A)*x*(1+t()*.15),t()-.5])}let G=e?rf(y?5:9,2+Dl(b*1.31)):1;function X($,H,K){return N.map(([re,ge,Ne])=>{let qe=re*H+K*g,ot=ge*H,et=qe*C-ot*O,he=qe*O+ot*C;return E(p+et,d+he,m+b*($+.06*Ne)+R*et+.052*he)})}let Y=X(-.42,1.12,0),q=[];for(let $=0;$<G;$++){let H=($+1)/G,K=1-H*H*H*F+(t()-.5)*.078,re=(t()-.5)*.059;q.push([X(H-.09/G,K,re),.84+t()*.24]),e?q.push([X(H-.033/G,K*.966,re),1.06],[X(H,K*.944,re),.66]):q.push([X(H,K*.77,re),1.06])}for(let[$,H]of q){for(let K=0;K<M;K++){let re=(K+1)%M,ge=H*(.94+t()*.103);l(Y[K],Y[re],$[re],B,ge),l(Y[K],$[re],$[K],B,ge*1.012)}Y=$}for(let $=0;$<M;$++)l(Y[$],Y[($+1)%M],E(p,d,m+b),B,1.12)}function h(){let p=new zt;p.setAttribute("position",new lt(r,3)),p.setAttribute("color",new lt(o,3)),p.computeVertexNormals();let d=new kt(p,new ui({vertexColors:!0}));d.castShadow=!0,d.receiveShadow=!0,d.name="Jointed outcrops",n.add(d)}return{rock:u,bake:h}}function Nm(i,e,t,n,r){let{instance:o,rod:c,rng:l}=i;c(e,t,n+r*.38,.031*r,r*.76,7362115);let u=new Je([3561539,3628620,4418390,5008719][Dl(l()*4)]);for(let h=0;h<4;h++){let p=r*(.49-h*.081);o("cone",e,t,n+r*(.389+h*.149),p,p,r*(.48-.043*h),u.clone().multiplyScalar(.9+h*.105),l()*Fl)}}function hw(i,e,t){let{rng:n,root:r}=i,o=[],c=[];for(let h of[-1,1])for(let p=0;p<(t?280:550);p++){let d=(n()-.36)*138,m=h*(3.8+sf(n(),1.73)*11.5),g=new Je(t?[8557141,11442768,9338177][p%3]:[7637570,9411648,6649665][p%3]),x=e.height(d,m)-.035,b=(t?.13:.07)+n()*(t?.55:.25);for(let y=0;y<12;y++){let v=n()*Fl*2,T=tf(v)*b,E=ef(v)*b,M=n()*.65,P=.5+n()*.45;o.push(d+M*T-E*.105,m+M*E+T*.105,x,d+M*T+E*.105,m+M*E-T*.105,x,d+T*(M+.29),m+E*(M+.29),x+P*b);for(let C of[.63,.59,1.68])c.push(g.r*C,g.g*C,g.b*C)}}let l=new zt;l.setAttribute("position",new lt(o,3)),l.setAttribute("color",new lt(c,3));let u=new kt(l,new li({side:bn,vertexColors:!0}));u.name="Grass tufts",r.add(u)}function Bm(i,e){let{rng:t,instance:n,box:r,rod:o}=i,{obstacles:c,height:l}=e,u=e.key==="valley",{rock:h,bake:p}=lw(i,u);for(let d of c){let{kind:m,x:g,y:x,z:b,h:y,rx:v,ry:T}=d;if(m==="pine"&&Nm(i,g,x,b,y),m==="stone"&&Il(i,d,u),m==="crag"){h(g,x,b,v,T,y,!1,d);for(let E=0;E<3;E++){let M=g+(t()-.5)*v*1.6,P=x+(t()-.5)*T*1.7;h(M,P,l(M,P),v*(.14+.27*t()),T*.38,y*(.26+t()*.43),!0,d)}}}$u(e.key,l,(...d)=>h(...d,!0)),qu(e.key,l,(...d)=>Nm(i,...d)),Yu(e.key,l,(d,m,g,x,b,y)=>{for(let v=0;v<18;v++){let T=.11+.42*sf(t(),4),E=t()*Fl*2,M=d+(t()*2-1)*(x-T),P=m+(t()*2-1)*(b-T),C=Om(g-y+T*.5,rf(g+y-T*.5,l(M,P))),O=u?[10249543,13406294,14199928,11370071][v%4]:[9080704,8749687,11251876][v%3];n("ball",M,P,C,T*1.8,T*1.3,T,O,E,!1)}}),Zu(e,(d,m,g)=>{o(d,m,g+.375,.044,.75,8934968),o(d,m,g+.69,.05,.096,15847271),r(d,m,g+.803,.092,.092,.096,7356965)}),hw(i,e,u),p()}var{PI:rr,sign:uw}=Math,fw=13814201,pi=16446689,gn=2308932,of=5273474,af=11620407,Ll=16102205,dw=i=>[rr/2,i===1?0:rr,0],Pn=(i,e,t,n,r,o,c)=>i.box(e,t,n+.004,r,o,.003,c,0,!1);function zm(i){for(let[e,t,n]of[[7.2,1.2,.48],[8,-2.9,.42],[10.4,-1.2,.62],[11,2.9,.55]])i("stone",e,t,1.08,.86,n);i("car",16,1.2,1.95,1,1.3,{paint:15248182});for(let[e,t]of[[26,.75],[32,1.5],[41,2.25],[50,1.5],[56,.75]])i(t===2.25?"roof":"step",e,0,t===2.25?6:3,5.6,t);for(let e of[-1,1]){for(let t=-2;t<=4;t++){let n=18*t+(e===1?3:-2);i("hall",n,e*20.5,7.4,4,6.15+(t+2)%3*.9,{bay:t+3}),i("tree",n+8.8,e*15,.21,.21,5.4,{variant:(t+2)%4})}for(let t=-2;t<=3;t++)i("lamp",t*18+2,e*14,.22,.22,7.4)}}function pw(i,e){let{x:t,y:n,rx:r,ry:o,h:c,paint:l}=e,{box:u,rod:h}=i;u(t,n,.46,r*2-.08,o*2-.18,.43,l),u(t,n,.67,r*2-.05,o*2-.1,.1,gn),u(t,n,.942,r*2-.24,o*2-.24,.48,2967637),u(t,n,c-.064,r*2,o*2,.128,l);for(let p of[-1,1]){let d=n+p*(o-.097);u(t,d,.944,.105,.067,.48,gn),u(t-.78,d,.944,.075,.067,.48,gn),u(t+.65,d,.944,.12,.067,.48,l);for(let m of[-1,1]){let g=t+m*1.24;h(g,n+p*(o-.11),.307,.307,.213,2435887,[rr/2,0,0]),h(g,n+p*(o-.033),.307,.182,.022,11254201,[rr/2,0,0]),h(g,n+p*(o-.013),.307,.071,.023,gn,[rr/2,0,0]),u(t+m*(r-.095),d,.94,.095,.088,.48,l),u(t+m*(r-.035),n+p*.62,.536,.065,.42,.145,m===1?pi:13317159)}u(t+p*(r-.026),n,.335,.051,1.75,.143,gn),u(t+p*(r-.021),n,.52,.042,.49,.134,pi),Pn(i,t,n+p*.858,c,3.64,.071,gn)}Pn(i,t,n,c,1.08,1.08,pi),Pn(i,t,n,c+.003,.78,.257,af),Pn(i,t,n,c+.003,.257,.78,af)}function mw(i,e){let{box:t}=i,{x:n,y:r,rx:o,ry:c,h:l,kind:u}=e,h=2*o,p=2*c,d=u==="roof",m=d?2319199:4478813;t(n,r,(l-.16)/2,h-.02,p-.06,l-.16,fw),t(n,r,l-.15,h-.006,p-.01,.11,m),t(n,r,l-.05,h,p,.1,d?9349028:12040626);for(let g=1;g<h/2;g++)Pn(i,n-o+g*2,r,l,.016,p-.16,7634557);for(let g=-2;g<=2;g++)Pn(i,n,r+2.1*g,l,h-.12,.016,7568764);for(let g of[-1,1]){let x=r+g*(c-.074),b=n+g*o;Pn(i,n,x-g*.18,l,h-.22,.16,pi),Pn(i,n,x-g*1.45,l,h-.1,.075,pi),Pn(i,b-g*.145,r,l+.003,.28,p-.2,gn);for(let y=-15;y<=15;y++)t(b-g*.176,r+y*.348,l+.011,.29,.161,.003,Ll,.45,!1);for(let y of[-1,1])i.sign(l.toFixed(2)+" m",b+g*.005,r+y*3.4,l-.419,1.8,.38,[rr/2,g*rr/2,0],"#fff5d8","#28464c");if(i.sign(l.toFixed(2)+" m",n,x-g*.83,l+.016,2.14,.45,[0,0,-rr/2],"#f7f2d8","#395c60"),d)for(let y=-2;y<=2;y++){let v=n+2.34*y;t(v,x,1.174,2.17,.034,1.33,gn);for(let T=-1;T<=1;T++)t(v+T*.686,x+g*.024,1.18,.63,.04,1.18,of);t(v,x+g*.047,1.46,2.13,.047,.05,gn)}else for(let y=-1;y<=1;y++){t(n+y*1.96,x,l*.37,.022,.017,l*.71,9997951);for(let v of[-1,1])i.rod(n+y*1.96+v*.79,x,l*.38,.046,.021,7761762,[rr/2,0,0])}}}function gw(i,e){let{box:t}=i,{x:n,y:r,h:o,rx:c,ry:l,bay:u}=e,h=uw(r),p=r-h*(l-.5),d=h===1?af:2383975;t(n,r+h*.25,o/2-.08,2*c,2*l-.5,o-.16,14143679),t(n,r,o-.14,2*c,2*l,.28,gn),t(n,p,o-.64,2*c,.16,.73,d),t(n,p,.37,2*c,.09,.74,9539205);for(let m=0;m<4;m++){let g=n-5.47+m*3.64;t(g,p,2.04,3.41,.17,4.08,gn),t(g,p-h*.091,2,3.09,.078,3.93,7898761);for(let x=1;x<=8;x++)t(g,p-h*.139,x*.436,3.09,.028,.024,4872797);for(let x=-1;x<2;x++)t(g+x*.93,p-h*.15,2.85,.852,.041,.33,3098964);t(g,p-h*.23,4.18,3.58,.53,.117,gn),t(g,p-h*.466,4.09,.76,.056,.141,pi),t(g,p,4.98,3.4,.13,.72,of),t(g,p-h*.093,4.98,.056,.034,.76,15458762);for(let x of[-1,1])t(g+x*1.7,p-h*.18,.57,.123,.296,1.14,Ll)}for(let m of[-1,1]){let g=n+m*(c-.17);t(g,r,.4,.135,2*l,.8,9539205);for(let x=-1;x<=1;x++)t(g,r+x*2.4,3.3,.17,1.96,2.51,pi),t(g+m*.098,r+x*2.4,3.3,.06,1.8,2.34,of),t(g+m*.13,r+x*2.4,3.82,.06,1.87,.086,pi)}i.sign((h===1?"RESCUE  ":"SERVICE  ")+"0"+u,n,p-h*.087,o-.64,4.08,.54,dw(h),"#fff9e7",h===1?"#ae4c36":"#246067")}function _w(i,e){let{x:t,y:n,h:r}=e,{rod:o,box:c}=i;o(t,n,r*.5,.079,r,gn),o(t,n,.41,.186,.82,Ll),o(t,n,.1,.215,.2,gn),c(t,n,r-.27,.32,.31,.52,gn),c(t,n,r-.09,1.34,.39,.18,gn);for(let l of[-1,1])c(t+l*.421,n,r-.191,.431,.34,.04,pi)}function Vm(i,e){ir(i,0,0,0,185,19.8,7502459);for(let t of[-1,1]){ir(i,0,13.2*t,0,185,6.6,13025976);for(let n=-29;n<=29;n++){let r=3*n;Pn(i,r,13.2*t,0,.022,6.57,8949127),Pn(i,r,7.95*t,0,.069,3.74,15656395),Pn(i,r,4.25*t,0,1.51,.076,pi)}for(let n of[5.88,6.04])Pn(i,0,n*t,0,184,.064,Ll);Pn(i,0,9.77*t,0,184,.094,pi)}for(let t of e.obstacles)t.kind==="hall"?gw(i,t):t.kind==="tree"?i.tree(t.x,t.y,0,t.h,t.variant):t.kind==="car"?pw(i,t):t.kind==="stone"?Il(i,t):t.kind==="lamp"?_w(i,t):mw(i,t)}var cf={track:"Test track",village:"Millbrook",valley:"Rock Valley",ridge:"Alpine ridge",slalom:"Pylon slalom",steps:"Steps",pavers:"Pavers",crossing:"Roof crossing"},{sin:jt,cos:Gm,min:Wm,max:Xm,abs:Ul,floor:Hm}=Math,es=i=>(i=Wm(1,Xm(0,i)),i*i*(3-2*i)),lf=(i,e)=>es((Xm(Ul(i),Ul(e))-3.5)/5);function vw(i){return i==="valley"?(e,t)=>lf(e,t)*(.55*jt(.153*e+.073*t)+.15*jt(.39*e+.19*t)+.08*Gm(.87*t)+.08*jt(.85*e-.91*t)+1.25*es((Ul(t-1.8*jt(.12*e))-4.8)/12)):i==="ridge"?(e,t)=>lf(e,t)*(1.42*jt(e*.15+.08*t)+.51*jt(t*.19+e*.06)+.24*jt(.32*e-.42*t)+.13*jt(.71*e+.21*t)):i==="steps"?(e,t)=>{let n=0;for(let r=0;r<8;r++){let o=6+2.5*r;n+=es((e-o)/.5)-es((e-o-24)/.5)+es((e-o-48)/.5)-es((e-o-72)/.5)}return .13*n}:i==="pavers"?(e,t)=>{let n=Hm(t/2),r=e-(n&1?1.5:0),o=Hm(r/3),c=r-3*o,l=t-2*n;return lf(e,t)*(.026+(.09+.035*jt(.77*o-n))*jt(3.27*o+87.31*n)+.067*jt(.33*o+.65*n))*es(Wm(c,l,3-c,2-l)*2)}:()=>0}function yw(i,e){let t=[],n=(r,o,c,l,u,h,p={})=>{let d=e(o,c);t.push({x:o,y:c,rx:l,ry:u,z:d,h,kind:r,...p})};if(i==="crossing"&&zm(n),i==="village"){let r=[12866873,4618636,15384662,7243864,13882824];for(let o of[-1,1])for(let c=-4;c<=7;c++){let l=c*10+(c%2?1:-1);[20,60,-20].some(u=>Ul(l-u)<7)||(n("house",l,o*15.4,4.09,4.58,5.81,{wall:[15850432,11781308,10204091,14267548,15325613][(c+8+o)%5],roof:(c+o)%3===0?11426108:5465713}),n("tree",l+3,o*9.8,.19,.19,4.6,{season:(c+5+o)%3}))}for(let[o,c]of[-24,-10,4,12,26,42,52,71].entries())n("car",c,(o%2?1:-1)*5.16,2.17,.89,1.45,{paint:r[o%r.length]});for(let[o,c]of[-7,0,7,12,24,33,38,53].entries())n("person",c,(o%3===0?1:-1)*7.65,.45,.34,1.86,{shirt:r[(o+2)%5]});for(let[o,c]of[-12,12,28,50,69].entries())n("lamp",c,(o%2?-1:1)*6.85,.105,.105,5.55);n("drum",38,1.65,1,1,3)}if(i==="ridge"||i==="valley"){let r=i==="valley";for(let o=-6;o<=12;o++)for(let c of[-1,1]){let l=6.2*o+1.25*jt(o*91+c*5),u=c*(9.8+1.8*jt(34*o+c))+1.3*jt(.11*l),h=(r?5:1.7)*(1+.54*jt(o*16+c*4));(r||o%3!==1)&&n("crag",l,u,2.85+.55*Gm(o),2.12+.3*jt(o),h),!r&&o%2===0&&n("pine",l+2.2,u+c*2.7,.29,.29,7+2*jt(o+c))}for(let[o,c,l,u]of[[-12,2,2],[36,1.5,2.1],[48,-2.2,r?.85:1.35,r],[66,.5,2.8]])n(u?"stone":"crag",o,c,1.45,1.28,l);r&&(n("stone",55.5,-2.9,1.12,.87,.5),n("stone",62,-2.9,1.32,1.04,.63))}if(i==="slalom")for(let r=-4;r<=9;r++){let o=r*9.15+1,c=r>3?2.7*jt(r*1.61):5.8*(r%2?1:-1);n("pylon",o,c,.62,.62,2.8,{id:r+5}),r>3&&n("pylon",o,c>0?6.7:-6.7,.62,.62,2.8,{id:r+5})}if(i==="steps"||i==="pavers"||i==="slalom")for(let r=-2;r<=5;r++)for(let o of[-1,1])n("rail",r*15,o*9.2,7.51,.13,.85);return t}function k2(i="track",e=!1){if(!Object.hasOwn(cf,i))throw Error("Unknown course "+i);let t=vw(i),n=yw(i,t);e&&i==="village"&&(n.find(l=>l.kind==="car"&&l.x===26).x=31);let r=["track","village","slalom","crossing"].includes(i),o={key:i,narrow:e,label:cf[i],flat:r,height:t,obstacles:n},c={...o,obstacles:Em({...o,obstacles:n.map(l=>({...l}))})};return c.mount=l=>{let u=new ai;u.name=cf[i],l.add(u);let h=Cm(u,i),{sun:p,horizon:d}=Rm(l,u,i,h);Pm(h,c),i==="track"?Im(h,o):i==="village"?Dm(h,o):i==="crossing"?Vm(h,o):i==="ridge"||i==="valley"?Bm(h,o):Lm(h,o),h.flush();function m(v=0,T=0){d.position.set(v*.98,T*.98,0),p.target.position.set(v,T,0),p.position.set(v-7,T-10,16)}m();let g=l.fog,x=l.background,b={cloud:new Je(662309),map:new Je(1058096)},y="";return m.layer=v=>{if(y===v)return;y=v;let T=v==="world";for(let E of u.children)!E.isLight&&E!==p.target&&(E.visible=T);l.fog=T?g:null,l.background=T?x:b[v]},m.dispose=()=>{u.removeFromParent();let v=new Set,T=new Set;u.traverse(E=>{E.material&&v.add(E.material),E.geometry&&T.add(E.geometry),E.isInstancedMesh&&E.dispose()});for(let E of T)E.dispose();for(let E of v)E.map?.dispose(),E.dispose();p.shadow.dispose()},m},c}export{Tt as a,or as b,It as c,Ma as d,xi as e,ro as f,gt as g,wn as h,En as i,Lr as j,jf as k,od as l,hd as m,Ta as n,Aa as o,ah as p,ww as q,on as r,ms as s,Ua as t,Mh as u,Pd as v,Id as w,oE as x,sp as y,cn as z,bn as A,Gy as B,Jn as C,j as D,Dt as E,an as F,Je as G,li as H,An as I,lt as J,zt as K,kt as L,_r as M,yn as N,ai as O,eu as P,Fo as Q,gc as R,nu as S,iu as T,Wr as U,ru as V,Vo as W,su as X,ou as Y,ui as Z,cu as _,Tl as $,vm as aa,cf as ba,k2 as ca};
/*! Bundled license information:

three/build/three.core.js:
three/build/three.module.js:
  (**
   * @license
   * Copyright 2010-2025 Three.js Authors
   * SPDX-License-Identifier: MIT
   *)
*/

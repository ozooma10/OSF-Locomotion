// Each lane contains capsule Y, caption, capsule X and 19 world-space joints, in millimetres.
function makePoseView(root, canvas) {
  const ctx=canvas.getContext('2d');
  const mix=(a,b,t)=>a.map((x,i)=>x+(b[i]-x)*t);
  const plus=(a,x,y,z)=>[a[0]+x,a[1]+y,a[2]+z];
  const swatches={};
  function ink(name) {
    if(!swatches[name]){
      const tag=document.createElement('span');
      tag.hidden=true;tag.style.color='var(--'+name+')';
      root.append(tag);swatches[name]=tag;
    }
    return getComputedStyle(swatches[name]).color;
  }
  const tone=(a,b,t)=>'color-mix(in srgb, '+a+' '+(100-t)+'%, '+b+')';
  return function render(rows, angle, titles, highlight, legWidth=0) {
    const w=canvas.clientWidth, h=Math.round(w*.49+80);
    if(!w)return;
    const dpr=Math.min(devicePixelRatio||1,2);
    if (canvas.width!==Math.round(w*dpr) || canvas.height!==Math.round(h*dpr)) {
      canvas.width=Math.round(w*dpr); canvas.height=Math.round(h*dpr);
      canvas.style.height=h+'px';
    }
    ctx.setTransform(dpr,0,0,dpr,0,0);
    const fg=ink('foreground'), bg=ink('background'), hot=ink('orange'), cool=ink('blue');
    const ground=tone(bg,fg,6), dim=tone(bg,fg,22);
    const rad=angle*Math.PI/180, c=Math.cos(rad), s=Math.sin(rad);
    const unit=legWidth?Math.min((h-80)/1.25,w/(legWidth*2)):Math.min((h-80)/2.04,w/4.18);
    function label(text,x,y,size,color,weight=500) {
      ctx.fillStyle=color; ctx.font=weight+' '+size+'px "Segoe UI", sans-serif';
      ctx.textAlign='center'; ctx.fillText(text,x,y);
    }
    function line(a,b,color,thick) {
      ctx.beginPath(); ctx.moveTo(a[0],a[1]); ctx.lineTo(b[0],b[1]);
      ctx.strokeStyle=color; ctx.lineWidth=thick; ctx.stroke();
    }
    function ellipse(x,y,rx,ry,fill) {
      ctx.beginPath(); ctx.ellipse(x,y,rx,ry,0,0,2*Math.PI); ctx.fillStyle=fill; ctx.fill();
    }
    for(let lane=0;lane<2;lane++){
      const row=rows[lane], axis=row[0]/1000, lateral=row[2]/1000;
      const joints=[];
      for(let i=3;i<row.length;i+=3) joints.push([row[i]/1000-lateral,row[i+1]/1000-axis,row[i+2]/1000]);
      const mid=w*(.25+.5*lane), ymin=h-45;
      const point=([x,y,z])=>[mid+unit*(y*c-x*s),ymin-unit*(z-.12*(x*c+y*s)),x*c+y*s];
      ctx.save();
      ctx.beginPath();ctx.rect(lane*w/2,0,w/2,h);ctx.clip();
      const gradient=ctx.createLinearGradient(0,0,0,h);
      gradient.addColorStop(0,bg);gradient.addColorStop(1,ground);
      ctx.fillStyle=gradient;ctx.fillRect(lane*w/2,0,w/2,h);
      for(let j=-6;j<=6;j++) {
        const v=j/2-Math.abs(axis%0.5)*Math.sign(axis);
        line(point([-3,v,0]),point([3,v,0]),tone(bg,fg,14),.7);
        const u=j/2-lateral%0.5;
        line(point([u,-3,0]),point([u,3,0]),tone(bg,fg,14),.7);
      }
      const zero=point([0,0,0]);
      line([zero[0],zero[1]-unit*.055],[zero[0],zero[1]+unit*.055],cool,1.5);
      const parts=[];
      function body(a,b,r1,r2,color,depth=0) {
        const p=point(a), v=point(b);
        parts.push([(p[2]+v[2])*.5+depth,()=>{
          ctx.save();ctx.translate(p[0],p[1]);ctx.rotate(Math.atan2(v[1]-p[1],v[0]-p[0]));
          const len=Math.hypot(p[0]-v[0],p[1]-v[1]), x=r1*unit,y=r2*unit;
          const g=ctx.createLinearGradient(0,-x,0,x);
          g.addColorStop(0,tone(color,bg,20));g.addColorStop(.35,color);g.addColorStop(1,tone(color,fg,30));
          ctx.beginPath();ctx.moveTo(0,-x);ctx.lineTo(len,-y);
          ctx.arc(len,0,y,-Math.PI/2,Math.PI/2);ctx.lineTo(0,x);
          ctx.arc(0,0,x,Math.PI/2,Math.PI*1.5);ctx.fillStyle=g;ctx.fill();
          ctx.strokeStyle=tone(bg,fg,30);ctx.lineWidth=.55;ctx.stroke();ctx.restore();
        }]);
      }
      const [hip,lumbar,chest,neck,head]=joints;
      const middle=mix(joints[5],joints[9],.5);
      const armor=tone(bg,fg,68), suit=tone(bg,fg,53), dark=tone(bg,fg,82);
      const center=mix(joints[13],joints[16],.5);
      body(middle,hip,.114,.104,dark);
      if(!legWidth){
        body(mix(middle,hip,.6),chest,.099,.107,suit);
        body(lumbar,mix(center,neck,.12),.115,.135,armor);
        body(mix(joints[13],joints[16],.23),mix(joints[13],joints[16],.77),.089,.089,armor);
        body(neck,head,.058,.052,suit,-.04);
        body(plus(head,0,0,-.025),plus(head,0,0,.06),.084,.098,armor,.048);
        const across=joints[16].map((v,i)=>v-joints[13][i]);
        const width=Math.hypot(across[0],across[1])||1;
        const ax=across[0]/width,ay=across[1]/width;
        const visor=d=>plus(head,ax*d-ay*.074,ay*d+ax*.074,.034);
        if(ax*s-ay*c>-.16)body(visor(-.049),visor(.049),.032,.032,cool,.072);
      }
      for(let k=0;k<2;k++) {
        const [thigh,knee,ankle,toe]=joints.slice(5+4*k,9+4*k);
        const [shoulder,elbow,wrist]=joints.slice(13+3*k,16+3*k);
        const selected=k===highlight, color=selected?hot:cool;
        const base=point(ankle), dist=Math.max(.06,1-(ankle[2]-.115)*2.1);
        ctx.globalAlpha=.19*dist;
        ellipse(base[0],base[1]+unit*ankle[2],unit*.16,unit*.025,fg);ctx.globalAlpha=1;
        body(thigh,knee,.09,.061,selected?color:armor);
        body(knee,knee,.062,.062,dark,.01);
        body(mix(knee,ankle,.08),ankle,.064,.037,selected?tone(hot,suit,18):suit);
        // Align a schematic boot to the measured ankle-to-toe axis.
        const dx=toe[0]-ankle[0], dy=toe[1]-ankle[1], dz=toe[2]-ankle[2];
        const horizontal=Math.hypot(dx,dy)||1;
        const pitch=Math.atan2(dz,horizontal)+.59;
        const shift=(p,a,b)=>plus(p,dx/horizontal*(a*Math.cos(pitch)-b*Math.sin(pitch)),
          dy/horizontal*(a*Math.cos(pitch)-b*Math.sin(pitch)),a*Math.sin(pitch)+b*Math.cos(pitch));
        const heel=shift(ankle,-.015,-.065), fore=shift(toe,.035,.016);
        body(ankle,heel,.05,.048,dark);
        body(heel,fore,.043,.03,color,.01);
        body(mix(ankle,heel,.4),shift(toe,-.026,.036),.048,.033,color,.018);
        if(!legWidth){
          body(shoulder,elbow,.067,.046,armor,.012);
          body(elbow,wrist,.05,.031,suit,.015);
          body(wrist,mix(elbow,wrist,1.36),.037,.044,dark,.018);
        }
      }
      parts.sort((a,b)=>a[0]-b[0]).forEach(v=>v[1]());
      ctx.fillStyle=bg;ctx.fillRect(lane*w/2,0,w/2,34);
      label(titles[lane],mid,22,Math.max(13,Math.min(19,w*.025)),fg,600);
      label(row[1],mid,h-9,Math.max(11,Math.min(14,w*.02)),fg,600);
      ctx.restore();
    }
    line([w*.5,0],[w*.5,h],dim,1);
  };
}

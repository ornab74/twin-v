/** Prior-map A*: surveyed/static shelf geometry ONLY, never live unknown object truth. */
export function planRoute(map,start,goal,{resolution=.30,radius=.74}={}) {
 const b=map.bounds,shelves=map.shelves||[];
 const free=(x,y)=>x>=b.minX+radius&&x<=b.maxX-radius&&y>=b.minY+radius&&y<=b.maxY-radius&&shelves.every(o=>Math.hypot(Math.max(Math.abs(x-o.x)-o.width/2,0),Math.max(Math.abs(y-o.y)-o.depth/2,0))>radius);
 const visible=(a,c)=>{const n=Math.ceil(Math.hypot(c.x-a.x,c.y-a.y)/(resolution*.35));for(let i=0;i<=n;i++){const t=n?i/n:0;if(!free(a.x+(c.x-a.x)*t,a.y+(c.y-a.y)*t))return false;}return true;};
 if(!free(start.x,start.y)||!free(goal.x,goal.y))return{ok:false,points:[],reason:'Start or goal is outside the traversable prior map'};
 if(visible(start,goal))return{ok:true,points:[{x:start.x,y:start.y},{x:goal.x,y:goal.y}],visited:0,source:'known static map'};
 const nx=Math.ceil((b.maxX-b.minX)/resolution)+1,ny=Math.ceil((b.maxY-b.minY)/resolution)+1;
 const point=i=>({x:b.minX+(i%nx)*resolution,y:b.minY+Math.floor(i/nx)*resolution});
 const key=p=>Math.round((p.x-b.minX)/resolution)+nx*Math.round((p.y-b.minY)/resolution);
 const begin=key(start),end=key(goal),g=new Float64Array(nx*ny).fill(Infinity),parent=new Int32Array(nx*ny).fill(-1),closed=new Uint8Array(nx*ny),heap=[];
 function push(v){heap.push(v);let i=heap.length-1;while(i){const p=(i-1)>>1;if(heap[p].f<=v.f)break;heap[i]=heap[p];i=p;}heap[i]=v;}
 function pop(){const top=heap[0],last=heap.pop();if(heap.length){let i=0;while(2*i+1<heap.length){let j=2*i+1;if(j+1<heap.length&&heap[j+1].f<heap[j].f)j++;if(heap[j].f>=last.f)break;heap[i]=heap[j];i=j;}heap[i]=last;}return top;}
 const h=i=>{const p=point(i);return Math.hypot(p.x-goal.x,p.y-goal.y);};g[begin]=0;push({id:begin,f:h(begin)});let visited=0,found=false;
 while(heap.length&&visited<30000){const{id}=pop();if(closed[id])continue;closed[id]=1;visited++;if(id===end){found=true;break;}const ix=id%nx,iy=Math.floor(id/nx),p=point(id);
  for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++){if(!dx&&!dy)continue;const x=ix+dx,y=iy+dy;if(x<0||y<0||x>=nx||y>=ny)continue;const k=x+nx*y;if(closed[k])continue;const q=point(k);if(!free(q.x,q.y)||!visible(p,q))continue;const d=g[id]+resolution*Math.hypot(dx,dy);if(d<g[k]){g[k]=d;parent[k]=id;push({id:k,f:d+h(k)});}}
 }
 if(!found)return{ok:false,points:[],visited,reason:'No route through the inflated prior map'};
 const raw=[];for(let i=end;i!==-1;i=parent[i]){raw.push(point(i));if(i===begin)break;}raw.reverse();raw[0]={x:start.x,y:start.y};raw[raw.length-1]={x:goal.x,y:goal.y};
 const points=[raw[0]];let i=0;while(i<raw.length-1){let j=raw.length-1;while(j>i+1&&!visible(raw[i],raw[j]))j--;points.push(raw[j]);i=j;}
 return{ok:true,points,visited,source:'A* over known static shelves; live obstacles excluded',resolution,inflationRadius:radius};
}

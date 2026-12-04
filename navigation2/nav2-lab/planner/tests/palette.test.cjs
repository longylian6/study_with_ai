const {test}=require('node:test');
const assert=require('node:assert/strict');
const {costmapColor}=require('../dist/palette.js');
test('RViz costmap special values retain transparency and obstacle colors',()=>{
 assert.deepEqual(costmapColor(0),[0,0,0,0]);
 assert.deepEqual(costmapColor(253),[0,255,255,255]);
 assert.deepEqual(costmapColor(254),[255,0,255,255]);
 assert.deepEqual(costmapColor(255),[112,137,134,255]);
});
test('inflation colors use Nav2 OccupancyGrid conversion before RViz palette',()=>{
 for(let c=1;c<=252;c++){
  const occupancy=1+Math.floor(97*(c-1)/251);
  const red=Math.floor(255*occupancy/100);
  assert.deepEqual(costmapColor(c),[red,0,255-red,255]);
 }
});
test('unvisited cells and walls keep costmap colors during search',()=>{
 const {cellColor}=require('../dist/palette.js');
 for(const cost of [0,18,180,254]){
  assert.deepEqual(cellColor(cost,Infinity,true,true),costmapColor(cost));
  assert.deepEqual(cellColor(cost,42,false,true),costmapColor(cost));
 }
 assert.notDeepEqual(cellColor(0,42,true,true),costmapColor(0));
 assert.deepEqual(cellColor(254,42,true,true),costmapColor(254));
});

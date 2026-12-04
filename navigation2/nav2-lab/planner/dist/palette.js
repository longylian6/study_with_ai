/* Nav2 raw costs -> OccupancyGrid -> RViz Humble "costmap" palette.
 * Sources:
 * https://github.com/ros-navigation/navigation2/blob/humble/nav2_costmap_2d/src/costmap_2d_publisher.cpp
 * https://github.com/ros2/rviz/blob/humble/rviz_default_plugins/src/rviz_default_plugins/displays/map/palette_builder.cpp
 */
(function(root){
 'use strict';
 function costmapColor(cost){
  if(cost===0)return [0,0,0,0];
  if(cost===253)return [0,255,255,255];
  if(cost===254)return [255,0,255,255];
  if(cost===255)return [112,137,134,255];
  const occupancy=1+Math.floor(97*(cost-1)/251);
  const red=Math.floor(255*occupancy/100);
  return [red,0,255-red,255];
 }
 function cellColor(cost,value,searchLayer,heat,max=100){
  if(cost>=253||!searchLayer||!heat||!Number.isFinite(value))return costmapColor(cost);
  const colors=[[35,77,119],[39,125,134],[163,146,65],[204,72,41]];
  const t=Math.max(0,Math.min(1,value/max))*3,k=Math.min(2,Math.floor(t)),f=t-k;
  return [...colors[k].map((c,i)=>Math.round(c+(colors[k+1][i]-c)*f)),255];
 }
 const api={costmapColor,cellColor};
 root.PlannerPalette=api;
 if(typeof module!=='undefined'&&module.exports)module.exports=api;
})(typeof globalThis!=='undefined'?globalThis:this);

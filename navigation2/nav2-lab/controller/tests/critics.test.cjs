const {test}=require('node:test');
const assert=require('node:assert/strict');
const critics=require('../dist/critics.js');
const katex=require('../../vendor/katex/katex.min.js');
const {diagram}=require('../dist/critic-view.js');
test('all ten exported DWB critics have source explanation, math and diagram',()=>{
 const exported=['PreferForward','GoalDist','PathAlign','GoalAlign','PathDist','Oscillation','RotateToGoal','BaseObstacle','ObstacleFootprint','Twirling'].sort();
 assert.deepEqual(Object.keys(critics).sort(),exported);
 for(const [id,c]of Object.entries(critics)){
  assert.ok(c.what&&c.logic&&c.note&&c.params.length&&c.file);
  assert.doesNotThrow(()=>katex.renderToString(c.formula,{throwOnError:true,strict:false}));
  assert.match(diagram(id),/<svg/);assert.ok(!diagram(id).includes('undefined'));
 }
});

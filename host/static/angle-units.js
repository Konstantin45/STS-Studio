'use strict';
const AngleUnits = (() => {
  let counts=false;
  try {counts=localStorage.getItem('sts-angle-unit')==='counts';} catch {}
  const scale=()=>counts?4096/360:1;
  const toDisplay=degrees=>degrees*scale();
  const toDegrees=value=>value/scale();
  const suffix=order=>(counts?'counts':'°')+(order===1?'/s':order===2?'/s²':'');
  const axisValue=(degrees,index)=>counts?degrees*(index===0?16384:4096)/360:degrees;
  const format=(value,precision=2)=>counts?String(Math.round(value)||0):fmt(value,precision);
  const input=(value,precision=2)=>counts?String(Math.round(value)||0):value.toFixed(precision);
  function toggle() {
    counts=!counts;
    try {localStorage.setItem('sts-angle-unit',counts?'counts':'degrees');} catch {}
  }
  return {get counts(){return counts;},scale,toDisplay,toDegrees,suffix,axisValue,format,input,toggle};
})();

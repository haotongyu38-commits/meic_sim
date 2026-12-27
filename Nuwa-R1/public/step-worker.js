/* Open CASCADE runs off the UI thread and never receives a filesystem path. */
if(typeof occtimportjs==='undefined')importScripts('./cad/occt-import-js.js')
onmessage=async({data})=>{
  try{
    const options={locateFile:file=>'./cad/'+file}
    if(data.embedded){
      const raw=atob(data.embedded)
      const compressed=new Uint8Array(raw.length)
      for(let i=0;i<raw.length;i++)compressed[i]=raw.charCodeAt(i)
      const stream=new Blob([compressed]).stream().pipeThrough(new DecompressionStream('gzip'))
      options.wasmBinary=new Uint8Array(await new Response(stream).arrayBuffer())
    }
    const oc=await occtimportjs(options)
    const input=new Uint8Array(data.buffer)
    const read=data.iges?oc.ReadIgesFile:oc.ReadStepFile
    const result=read(input,{linearUnit:'millimeter',linearDeflectionType:'absolute_value',linearDeflection:.45,angularDeflection:.42})
    if(!result.success||!result.meshes.length)throw Error('无可读实体')
    let faces=0
    const transfer=[]
    const meshes=result.meshes.map(m=>{
      if((faces+=m.index.array.length/3)>2000000)throw Error('三角面超过 200 万，请先简化装配体')
      const pos=new Float32Array(m.attributes.position.array),idx=new Uint32Array(m.index.array)
      const norm=m.attributes.normal?new Float32Array(m.attributes.normal.array):null
      transfer.push(pos.buffer,idx.buffer)
      if(norm)transfer.push(norm.buffer)
      return {pos,idx,norm,color:m.color}
    })
    postMessage({meshes},transfer)
  }catch(e){postMessage({error:'CAD 解析失败。'+(e.message||'请检查文件格式与完整性')})}
}

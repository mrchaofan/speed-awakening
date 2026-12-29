// npm 安装 Khronos gltf-validator 2.0.0-dev.3.10 后，从工程根目录执行。
const fs=require('node:fs')
const path=require('node:path')
const validator=require('gltf-validator')
function list(dir) {
  return fs.readdirSync(dir,{withFileTypes:true}).flatMap(f=>{
    const name=path.join(dir,f.name)
    return f.isDirectory()?list(name):name.endsWith('.glb')?[name]:[]
  })
}
async function main(){
  const files=['Models/Cars','Models/Assemblies','Models/Wheels'].flatMap(list).sort()
  const summary={validator:validator.version(),count:files.length,errors:0,warnings:0,infos:0,types:{},files:{}}
  for(const file of files){
    const data=await validator.validateBytes(new Uint8Array(fs.readFileSync(file)),{uri:file,maxIssues:1000,writeTimestamp:false})
    const issues=data.issues
    const record={vertices:data.info.totalVertexCount,triangles:data.info.totalTriangleCount,errors:issues.numErrors,warnings:issues.numWarnings,infos:issues.numInfos}
    for (const tag of ['errors','warnings','infos']) summary[tag]+=record[tag]
    summary.files[file]=record
    for(const item of issues.messages) {
      let code=item.code
      if(!summary.types[code])summary.types[code]={first:file,detail:item.message,severity:item.severity,count:0}
      summary.types[code].count++
    }
  }
  const dir='stage3/验收'
  fs.mkdirSync(dir,{recursive:true})
  fs.writeFileSync(path.join(dir,'glTF.json'),JSON.stringify(summary,null,1)+'\n')
  console.log(summary.count,summary.errors,summary.warnings,summary.infos,summary.types)
  if(summary.errors>0)process.exitCode=1
}
main().catch(e=>{console.error(e);process.exitCode=1})

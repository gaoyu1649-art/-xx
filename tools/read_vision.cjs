// 仅从 ST-Link 的 SWD MEM-AP 读取 vision_log。没有复位、暂停、烧写或 CPU 调试会话。
// node tools/read_vision.cjs --check | --read [Debug|Release] | --decode 文件.bin
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const { execFileSync } = require('node:child_process');
const root = path.resolve(__dirname, '..');
const pre = 128, first = 768, last = 128, header = 100, events = 32;
const data = header + events * 8, bytes = data + 16 * (pre + first + last);
const [mode, arg] = process.argv.slice(2);

function capture(profile, check) {
  if (!['Debug','Release'].includes(profile)) throw Error('指定 Debug 或 Release');
  const elf = path.join(root, 'build', profile, 'CarrotCup.elf');
  const syms = execFileSync('arm-none-eabi-nm', ['-S', '--defined-only', elf], {encoding:'utf8'});
  const match = /^([\da-f]+)\s+([\da-f]+)\s+B vision_log\r?$/mi.exec(syms);
  if (!match) throw Error('ELF 不含 vision_log，请检查本轮烧录的版本');
  const addr = parseInt(match[1],16);
  if (parseInt(match[2],16)!==bytes || addr<0x20000000 || addr+bytes>0x2000c000)
    throw Error('记录区布局与 VLG1 不符');
  const home = process.env.OPENOCD_HOME || 'D:/stm32+/tools/xpack/xpack-openocd-0.12.0-7';
  const ocd = path.join(home, 'bin', 'openocd.exe');
  const scripts = path.join(home,'openocd','scripts');
  const folder = path.join(root, 'build', 'vision-logs');
  fs.mkdirSync(folder,{recursive:true});
  const name = 'vision-' + new Date().toISOString().replace(/[:.]/g,'-') + '.bin';
  const commands = [
    'transport select swd', 'source [find target/swj-dp.tcl]',
    'swj_newdap car cpu -irlen 4 -expected-id 0x1ba01477',
    'dap create car.dap -chain-position car.cpu',
    'target create car.mem mem_ap -dap car.dap -ap-num 0',
    'adapter speed 480', 'gdb port disabled', 'telnet port disabled', 'tcl port disabled'
  ];
  if (!check) commands.push('init', 'dump_image '+name+' 0x'+match[1]+' '+bytes);
  commands.push('shutdown');
  console.log(profile, 'vision_log @ 0x'+match[1], bytes, 'bytes');
  execFileSync(ocd, ['-s', scripts, '-f','interface/stlink.cfg', '-c',commands.join('; ')],
    {cwd:folder,stdio:'inherit',timeout:20000,windowsHide:true});
  if (check) return;
  return path.join(folder, name);
}

function decode(file) {
  const b = fs.readFileSync(file);
  const word = i => b.readUInt32LE(i*4);
  if (b.length!==bytes || b.toString('ascii',0,4)!=='VLG1' || word(1)!==bytes)
    throw Error('没有找到本版记录。检查是否已切过循迹、是否复位，以及 Debug/Release 和 ELF 是否匹配。');
  const state = word(2), route = String.fromCharCode(word(3));
  const start = word(4), gate = word(5), end = word(6);
  const a = word(7), z = word(8), ev = word(9);
  if (state<1 || state>4 || ev>events) throw Error('记录头不完整');
  const frozen = state>=3;
  const time = ms => (ms-start)>>>0;
  const labels = ['opened','red_before','skipped_bytes','rx_bytes','red','green','unknown','uart_errors','red_confirmed','stops','resumes'];
  const diag = Object.fromEntries(labels.map((k,i)=>[k,word(14+i)]));
  const opened = state===2 || (frozen && diag.opened);
  const angle = i => Number(b.readFloatLE(i*4).toFixed(2));
  const summary = {
    state:['空','未出环','出环后','终点冻结','退出循迹冻结'][state],
    route:({n:1,w:2,h:3})[route] || null,
    gate_ms: opened ? time(gate) : null, end_ms:frozen ? time(end) : null,
    gate_yaw:angle(10), gate_arc:angle(11), peak_yaw:angle(12), peak_arc:angle(13),
    pre_blocks:a, post_blocks:z, post_missing:Math.max(0,z-first-last),
    diagnostics:frozen ? diag : '还在记录，统计在终点或切回遥控时保存'
  };
  let rows = [];
  const add = (ms,kind,raw='',skip='',light='',begin='') =>
    rows.push([time(ms),opened ? (ms-gate)|0 : '',kind,raw,skip,light,begin]);
  if (opened) add(gate,'GATE');
  if (frozen) add(end,state===3?'FINISH':'EXIT');
  for (let i=0; i<ev; i++) {
    const off = header + i*8;
    add(b.readUInt32LE(off), ['','JUNCTION','STOP','GO','UART_ERROR','TIMEOUT'][b.readUInt32LE(off+4)] || 'OTHER');
  }
  function block(index, kind) {
    const off=data+index*16, len=b[off+4], skip=b[off+5];
    if(len<1 || len>8 || skip>len) throw Error('数据块无效，请停车切回遥控后重读');
    const raw=b.subarray(off+8,off+8+len).toString('hex').toUpperCase().match(/../g).join(' ');
    add(b.readUInt32LE(off), kind, raw, skip, b[off+6]?String.fromCharCode(b[off+6]):'',b[off+7]);
  }
  for (let i=Math.max(0,a-pre);i<a;i++) block(i%pre,'PRE');
  for (let i=0;i<Math.min(z,first);i++) block(pre+i,'POST');
  for (let i=Math.max(first,z-last);i<z;i++) block(pre+first+(i-first)%last,'TAIL');
  rows.sort((l,r)=>l[0]-r[0]);
  const base = file.replace(/\.bin$/i,'');
  fs.writeFileSync(base+'.json', JSON.stringify(summary,null,2)+'\n');
  fs.writeFileSync(base+'.csv','ms_from_start,ms_from_gate,event,uart_hex,ignored_prefix_bytes,light_after_dma,first_block_of_dma\n'+rows.map(r=>r.join(',')).join('\n')+'\n');
  console.log(summary);
  for (const r of rows) if (!r[3]) console.log(r.slice(0,3).join(' '));
  console.log('原始记录和解析结果',base+'.{bin,csv,json}');
}

try {
  if (mode==='--decode' && arg) decode(path.resolve(arg));
  else if(mode==='--read') decode(capture(arg || 'Debug',false));
  else if(mode==='--check') capture(arg || 'Debug',true);
  else throw Error('用法：node tools/read_vision.cjs --check | --read [Debug|Release] | --decode 文件.bin');
} catch(e) { console.error(e.message); process.exitCode=1; }

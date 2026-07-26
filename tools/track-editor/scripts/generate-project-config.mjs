import fs from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const workspaceRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..', '..', '..');
const toolRoot = path.resolve(workspaceRoot, 'tools/track-editor');
const inputDir = process.argv[2] ? path.resolve(process.argv[2]) : path.resolve(workspaceRoot, 'src/hps/hps_description/tracks/default');
const outputDir = process.argv[3] ? path.resolve(process.argv[3]) : inputDir;
const publicTrackDir = path.resolve(toolRoot, 'public/project-data/tracks');
const projectConfigPath = path.resolve(toolRoot, 'public/project-config.json');

function toTrackOptionId(dirPath, fileName) {
  const trackId = path.basename(fileName, '.track.json');
  const parentName = path.basename(dirPath);
  const grandParentName = path.basename(path.dirname(dirPath));
  if ((parentName === 'default' || parentName === 'user') && grandParentName === 'tracks') {
    return `/${parentName}/${trackId}`;
  }
  return trackId;
}

// schema / 规格 / 黄金测试向量的唯一源在 hps_core，此处单向拷贝进 editor
// （editor 源码不得直接引用工作区路径，同步只经本适配脚本）。
async function syncSchemaFromHpsCore() {
  const schemaSourceDir = path.resolve(workspaceRoot, 'src/hps/hps_core/schemas');
  const schemaTargetDir = path.resolve(toolRoot, 'src/schema');
  const syncFiles = ['track.schema.json', 'track_path_spec.md', 'testdata/path_golden.json'];

  for (const relative of syncFiles) {
    const source = path.join(schemaSourceDir, relative);
    const target = path.join(schemaTargetDir, relative);
    try {
      await fs.mkdir(path.dirname(target), { recursive: true });
      await fs.copyFile(source, target);
      console.log(`Synced schema asset: ${relative}`);
    } catch (error) {
      console.warn(`[WARN] failed to sync ${relative}: ${error.message}`);
    }
  }
}

async function main() {
  await syncSchemaFromHpsCore();
  await fs.mkdir(publicTrackDir, { recursive: true });
  const entries = await fs.readdir(inputDir, { withFileTypes: true });
  const trackOptions = [];

  for (const entry of entries) {
    if (!entry.isFile() || !entry.name.endsWith('.track.json')) {
      continue;
    }
    const source = path.join(inputDir, entry.name);
    const target = path.join(publicTrackDir, entry.name);
    await fs.copyFile(source, target);
    const optionId = toTrackOptionId(inputDir, entry.name);

    trackOptions.push({
      id: optionId,
      label: optionId,
      relativePath: `/project-data/tracks/${entry.name}`,
      description: `来自 ${source}`,
    });
  }

  const config = {
    appTitle: 'HPS Track Editor',
    inputDir: path.relative(workspaceRoot, inputDir).replaceAll('\\', '/'),
    outputDir: path.relative(workspaceRoot, outputDir).replaceAll('\\', '/'),
    schemaPath: 'src/hps/hps_core/schemas/track.schema.json',
    defaultTrackId: trackOptions[0]?.id,
    trackOptions,
    notes: [
      '此文件由 scripts/generate-project-config.mjs 自动生成。',
      '如果项目 track 目录变化，请重新运行生成脚本。',
      '默认扫描 hps_description/tracks/default 中的 *.track.json 文件。',
    ],
  };

  await fs.writeFile(projectConfigPath, `${JSON.stringify(config, null, 2)}\n`, 'utf8');
  console.log(`Generated ${projectConfigPath}`);
}

main().catch((error) => {
  console.error(error);
  process.exitCode = 1;
});

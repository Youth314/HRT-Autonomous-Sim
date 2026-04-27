import fs from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const workspaceRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..', '..', '..');
const toolRoot = path.resolve(workspaceRoot, 'tools/track-editor');
const inputDir = process.argv[2] ? path.resolve(process.argv[2]) : path.resolve(workspaceRoot, 'src/hps/hps_core/tracks');
const outputDir = process.argv[3] ? path.resolve(process.argv[3]) : inputDir;
const publicTrackDir = path.resolve(toolRoot, 'public/project-data/tracks');
const projectConfigPath = path.resolve(toolRoot, 'public/project-config.json');

async function main() {
  await fs.mkdir(publicTrackDir, { recursive: true });
  const entries = await fs.readdir(inputDir, { withFileTypes: true });
  const trackOptions = [];

  for (const entry of entries) {
    if (!entry.isFile() || !entry.name.endsWith('.json')) {
      continue;
    }
    const source = path.join(inputDir, entry.name);
    const target = path.join(publicTrackDir, entry.name);
    await fs.copyFile(source, target);

    trackOptions.push({
      id: path.basename(entry.name, '.json'),
      label: path.basename(entry.name, '.json'),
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
    ],
  };

  await fs.writeFile(projectConfigPath, `${JSON.stringify(config, null, 2)}\n`, 'utf8');
  console.log(`Generated ${projectConfigPath}`);
}

main().catch((error) => {
  console.error(error);
  process.exitCode = 1;
});

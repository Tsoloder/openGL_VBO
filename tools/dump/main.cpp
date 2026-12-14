// 包结构检查工具：打印 header / 实体表 / 块表，排查数据侧问题用。
#include "meshview/pack_io.h"

#include <cstdio>
#include <cstring>

using namespace mvw;

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "用法: dump_pack <file.mvpack> [blocks|entities|all]\n");
        return 1;
    }
    const char* mode = (argc > 2) ? argv[2] : "all";

    PackReader r;
    const Status st = r.open(argv[1]);
    if (st != kOk) {
        std::fprintf(stderr, "打开失败: %s\n", status_name(st));
        return 2;
    }

    const FileHeader& h = r.header();
    std::printf("version=%u grid_type=%u cells=%llu nodes=%llu faces=%llu\n",
                h.version, h.grid_type,
                (unsigned long long)h.cell_count,
                (unsigned long long)h.node_count,
                (unsigned long long)h.face_count);
    std::printf("blocks(records)=%u max_block_id=%u fields=%u entities=%u root=%u\n",
                h.block_count, h.max_block_id, h.field_count, h.entity_count, h.root_entity);
    std::printf("bbox=[%.4f %.4f %.4f] - [%.4f %.4f %.4f] unit_scale=%g\n",
                h.bbox[0], h.bbox[1], h.bbox[2], h.bbox[3], h.bbox[4], h.bbox[5],
                h.unit_scale);

    if (std::strcmp(mode, "entities") == 0 || std::strcmp(mode, "all") == 0) {
        std::printf("\n-- entities --\n");
        for (u32 i = 0; i < r.entity_count(); ++i) {
            const EntityRecord* e = r.entity(i);
            if (!e) continue;
            std::printf("[%3u] id=%3u type=%-12s parent=%3d name=%-20s bbox=[%.4f %.4f %.4f]-[%.4f %.4f %.4f]\n",
                        i, e->id, entity_type_name(e->type),
                        (int)(e->parent == kNoEntity ? -1 : (int)e->parent),
                        e->name,
                        e->bbox[0], e->bbox[1], e->bbox[2],
                        e->bbox[3], e->bbox[4], e->bbox[5]);
        }
    }

    if (std::strcmp(mode, "blocks") == 0 || std::strcmp(mode, "all") == 0) {
        std::printf("\n-- blocks --\n");
        for (u32 i = 0; i < r.block_count(); ++i) {
            const BlockRecord* b = r.block(i);
            if (!b) continue;
            std::printf("[%3u] id=%3u kind=%u lod=%u ent=%3u cells=%llu vrts=%llu idx=%llu aux=%llu bbox=[%.4f %.4f %.4f]-[%.4f %.4f %.4f] origin=[%.3f %.3f %.3f] scale=[%g %g %g]\n",
                        i, b->id, b->kind, b->lod, b->entity_id,
                        (unsigned long long)b->cell_count,
                        (unsigned long long)(b->vertex_bytes / 8),
                        (unsigned long long)b->index_bytes,
                        (unsigned long long)b->aux_bytes,
                        b->bbox[0], b->bbox[1], b->bbox[2],
                        b->bbox[3], b->bbox[4], b->bbox[5],
                        b->origin[0], b->origin[1], b->origin[2],
                        b->scale[0], b->scale[1], b->scale[2]);
        }
    }

    r.close();
    return 0;
}
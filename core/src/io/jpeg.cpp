// JPEG lesen/schreiben über libjpeg-turbo. Fehler werden per setjmp/longjmp abgefangen.
#include <csetjmp>
#include <cstdio>
#include <cstdlib>
#include <cstring>
extern "C" {
#include "jpeglib.h"
#include "jerror.h"
}
#include "io/mesh_io.h"

namespace scany {
namespace {

struct ErrMgr {
  jpeg_error_mgr pub;
  jmp_buf jb;
};
void onError(j_common_ptr c) { longjmp(reinterpret_cast<ErrMgr*>(c->err)->jb, 1); }
void onMessage(j_common_ptr) {}
void onEmit(j_common_ptr c, int level) { if (level < 0) c->err->num_warnings++; }

// Speicherquelle: am Datenende wird ein künstliches EOI geliefert -> abgeschnittene Bilder bleiben teilweise lesbar.
const JOCTET kEoi[2] = {0xFF, JPEG_EOI};
void srcInit(j_decompress_ptr) {}
boolean srcFill(j_decompress_ptr c) {
  c->src->next_input_byte = kEoi;
  c->src->bytes_in_buffer = 2;
  return TRUE;
}
void srcSkip(j_decompress_ptr c, long n) {
  if (n <= 0) return;
  if ((size_t)n >= c->src->bytes_in_buffer) { srcFill(c); return; }
  c->src->next_input_byte += n;
  c->src->bytes_in_buffer -= (size_t)n;
}
void srcTerm(j_decompress_ptr) {}

// Ohne Objekte mit Destruktoren im longjmp-Bereich: Puffer wird von außen gestellt.
bool decodeHeader(jpeg_decompress_struct& c, ErrMgr& e, int channels, int denom) {
  if (setjmp(e.jb)) return false;
  if (jpeg_read_header(&c, TRUE) != JPEG_HEADER_OK) return false;
  if (c.image_width == 0 || c.image_height == 0 || (uint64_t)c.image_width * c.image_height > 400000000ull) return false;
  c.out_color_space = channels == 1 ? JCS_GRAYSCALE : JCS_RGB;
  if (c.jpeg_color_space == JCS_CMYK || c.jpeg_color_space == JCS_YCCK) return false;
  // libjpeg kennt keine Umwandlung RGB->Grau mancher Sonderfälle; Fehler landet im setjmp-Zweig
  c.scale_num = 1;
  c.scale_denom = (unsigned)(denom < 1 ? 1 : denom);
  c.dct_method = JDCT_ISLOW;
  c.do_fancy_upsampling = FALSE;
  c.do_block_smoothing = FALSE;
  jpeg_start_decompress(&c);
  return c.output_components == channels;
}

// Liefert die Anzahl der gelesenen Zeilen.
int decodeRows(jpeg_decompress_struct& c, ErrMgr& e, uint8_t* dst, size_t stride) {
  if (setjmp(e.jb)) return (int)c.output_scanline;
  while (c.output_scanline < c.output_height) {
    JSAMPROW rows[4];
    unsigned n = 0;
    for (; n < 4 && c.output_scanline + n < c.output_height; n++) rows[n] = dst + stride * (c.output_scanline + n);
    if (jpeg_read_scanlines(&c, rows, n) == 0) break;
  }
  return (int)c.output_scanline;
}

bool encodeImpl(jpeg_compress_struct& c, ErrMgr& e, const ImageU8& img, int quality, unsigned char** out, unsigned long* n) {
  if (setjmp(e.jb)) return false;
  jpeg_mem_dest(&c, out, n);
  c.image_width = (JDIMENSION)img.w;
  c.image_height = (JDIMENSION)img.h;
  c.input_components = img.ch;
  c.in_color_space = img.ch == 1 ? JCS_GRAYSCALE : img.ch == 4 ? JCS_EXT_RGBX : JCS_RGB;
  jpeg_set_defaults(&c);
  jpeg_set_quality(&c, quality, TRUE);
  c.dct_method = JDCT_ISLOW;
  if (img.ch != 1 && quality >= 92) {  // hohe Qualität: keine Farbunterabtastung
    c.comp_info[0].h_samp_factor = 1;
    c.comp_info[0].v_samp_factor = 1;
  }
  jpeg_start_compress(&c, TRUE);
  size_t stride = (size_t)img.w * img.ch;
  while (c.next_scanline < c.image_height) {
    JSAMPROW r = const_cast<JSAMPROW>(img.px.data() + stride * c.next_scanline);
    jpeg_write_scanlines(&c, &r, 1);
  }
  jpeg_finish_compress(&c);
  return true;
}

}  // namespace

ImageU8 jpegDecode(const uint8_t* data, size_t n, int channels, int scaleDenom) {
  if (!data || n < 4 || (channels != 1 && channels != 3)) return {};
  jpeg_decompress_struct c;
  ErrMgr e;
  std::memset(&c, 0, sizeof c);
  c.err = jpeg_std_error(&e.pub);
  e.pub.error_exit = onError;
  e.pub.output_message = onMessage;
  e.pub.emit_message = onEmit;
  if (setjmp(e.jb)) { jpeg_destroy_decompress(&c); return {}; }
  jpeg_create_decompress(&c);
  jpeg_source_mgr src;
  std::memset(&src, 0, sizeof src);
  src.init_source = srcInit;
  src.fill_input_buffer = srcFill;
  src.skip_input_data = srcSkip;
  src.resync_to_restart = jpeg_resync_to_restart;
  src.term_source = srcTerm;
  src.next_input_byte = data;
  src.bytes_in_buffer = n;
  c.src = &src;
  ImageU8 img;
  if (decodeHeader(c, e, channels, scaleDenom)) {
    img = ImageU8((int)c.output_width, (int)c.output_height, channels);
    int rows = decodeRows(c, e, img.px.data(), (size_t)img.w * channels);
    if (rows <= 0) img = {};
  }
  jpeg_destroy_decompress(&c);  // gibt auch halbfertige Zustände frei
  return img;
}

std::vector<uint8_t> jpegEncode(const ImageU8& img, int quality) {
  if (img.w <= 0 || img.h <= 0 || img.w > 65500 || img.h > 65500 || (img.ch != 1 && img.ch != 3 && img.ch != 4) ||
      img.px.size() < (size_t)img.w * img.h * img.ch)
    return {};
  quality = quality < 1 ? 1 : quality > 100 ? 100 : quality;
  jpeg_compress_struct c;
  ErrMgr e;
  std::memset(&c, 0, sizeof c);
  c.err = jpeg_std_error(&e.pub);
  e.pub.error_exit = onError;
  e.pub.output_message = onMessage;
  e.pub.emit_message = onEmit;
  if (setjmp(e.jb)) { jpeg_destroy_compress(&c); return {}; }
  jpeg_create_compress(&c);
  unsigned char* out = nullptr;
  unsigned long n = 0;
  bool ok = encodeImpl(c, e, img, quality, &out, &n);
  jpeg_destroy_compress(&c);
  std::vector<uint8_t> r;
  if (ok && out) r.assign(out, out + n);
  std::free(out);
  return r;
}

}  // namespace scany

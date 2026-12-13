// Copyright (C) 2011  Carl Rogers
// Released under MIT License
// license available in LICENSE file, or at http://www.opensource.org/licenses/mit-license.php

#include "cnpy.h"

#include <stdint.h>

#include <algorithm>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <regex>
#include <stdexcept>

char cnpy::BigEndianTest()
{
  int x = 1;
  return (((char*)&x)[0]) ? '<' : '>';
}

char cnpy::map_type(const std::type_info& t)
{
  if (t == typeid(float)) return 'f';
  if (t == typeid(double)) return 'f';
  if (t == typeid(long double)) return 'f';

  if (t == typeid(int)) return 'i';
  if (t == typeid(char)) return 'i';
  if (t == typeid(short)) return 'i';
  if (t == typeid(long)) return 'i';
  if (t == typeid(long long)) return 'i';

  if (t == typeid(unsigned char)) return 'u';
  if (t == typeid(unsigned short)) return 'u';
  if (t == typeid(unsigned long)) return 'u';
  if (t == typeid(unsigned long long)) return 'u';
  if (t == typeid(unsigned int)) return 'u';

  if (t == typeid(bool)) return 'b';

  if (t == typeid(std::complex<float>)) return 'c';
  if (t == typeid(std::complex<double>)) return 'c';
  if (t == typeid(std::complex<long double>)) return 'c';

  else
    return '?';
}

template <>
std::vector<char>& cnpy::operator+=(std::vector<char>& lhs, const std::string rhs)
{
  lhs.insert(lhs.end(), rhs.begin(), rhs.end());
  return lhs;
}

template <>
std::vector<char>& cnpy::operator+=(std::vector<char>& lhs, const char* rhs)
{
  // write in little endian
  size_t len = strlen(rhs);
  lhs.reserve(len);
  for (size_t byte = 0; byte < len; byte++) {
    lhs.push_back(rhs[byte]);
  }
  return lhs;
}

/** NumPy descr 如 '<f4'、'>f8'、'<i4'：元素字节数为末尾数字；atoi("<f4"[2]) 会得到 0，必须按数字解析。 */
static size_t word_size_from_descr_typestr(const std::string& typestr)
{
  size_t           last = 0;
  bool             any  = false;
  const std::regex digits_re("[0-9]+");
  for (std::sregex_iterator it(typestr.begin(), typestr.end(), digits_re); it != std::sregex_iterator(); ++it) {
    last = static_cast<size_t>(std::stoul(it->str()));
    any  = true;
  }
  if (!any || last == 0) throw std::runtime_error("parse_npy_header: could not parse element size from descr");
  return last;
}

/** 解析 .npy 内嵌的 Python dict 文本（不含 10 字节文件头） */
static void parse_npy_dict_string(const std::string& header, size_t& word_size, std::vector<size_t>& shape, bool& fortran_order)
{
  size_t loc1, loc2;

  // fortran order
  loc1 = header.find("'fortran_order'");
  if (loc1 == std::string::npos) throw std::runtime_error("parse_npy_header: failed to find 'fortran_order' keyword");
  loc1 += 16;
  fortran_order = (header.substr(loc1, 4) == "True" ? true : false);

  // shape
  loc1 = header.find("'shape'");
  if (loc1 == std::string::npos) throw std::runtime_error("parse_npy_header: failed to find 'shape' keyword");
  loc1 += 9;

  std::regex  shape_regex("\\(([0-9]+)?( *, *([0-9]+))* *,?\\)");
  std::smatch shape_match;
  if (!std::regex_search(header, shape_match, shape_regex)) {
    throw std::runtime_error("parse_npy_header: failed to parse shape");
  }
  std::string shape_str = shape_match.str();
  shape_str             = shape_str.substr(1, shape_str.size() - 2);
  std::regex           number_regex("[0-9]+");
  std::sregex_iterator numbers_begin(shape_str.begin(), shape_str.end(), number_regex);
  std::sregex_iterator numbers_end;
  for (std::sregex_iterator i = numbers_begin; i != numbers_end; ++i) {
    shape.push_back(std::stoi(i->str()));
  }

  // endian, word size, data type
  // data type
  loc1 = header.find("'descr'");
  if (loc1 == std::string::npos) throw std::runtime_error("parse_npy_header: failed to find 'descr' keyword");
  loc1 += 9;
  loc2                = header.find("'", loc1 + 1);
  std::string typestr = header.substr(loc1, loc2 - loc1);

  // endian
  // char endian = typestr[0];

  word_size = word_size_from_descr_typestr(typestr);
}

void cnpy::parse_npy_header(unsigned char* buffer, size_t& word_size, std::vector<size_t>& shape, bool& fortran_order)
{
  // NumPy 1.0 格式：魔数 6 + 版本 2 + header 长度 2 字节，字典从第 10 字节开始（勿用 buffer+9）
  uint16_t    header_len = *reinterpret_cast<uint16_t*>(buffer + 8);
  std::string header(reinterpret_cast<char*>(buffer + 10), header_len);
  parse_npy_dict_string(header, word_size, shape, fortran_order);
}

void cnpy::parse_npy_header(FILE* fp, size_t& word_size, std::vector<size_t>& shape, bool& fortran_order)
{
  char buffer[256];
  // NumPy 1.0: 6 (magic) + 2 (version) + 2 (header length LE) = 10 bytes before the dict; not 11.
  size_t res = fread(buffer, sizeof(char), 10, fp);
  if (res != 10) throw std::runtime_error("parse_npy_header: failed fread");
  // NumPy .npy 魔数为 6 字节：0x93 + "NUMPY"（勿与字符串 "\\x93NUMPY" 比较，否则会误判所有合法文件）
  if (static_cast<unsigned char>(buffer[0]) != 0x93U || std::memcmp(buffer + 1, "NUMPY", 5) != 0) {
    throw std::runtime_error("parse_npy_header: missing magic string");
  }

  uint16_t header_len = *reinterpret_cast<uint16_t*>(buffer + 8);
  res                 = fread(buffer, sizeof(char), header_len, fp);
  if (res != header_len) throw std::runtime_error("parse_npy_header: failed fread");

  std::string header(buffer, header_len);
  parse_npy_dict_string(header, word_size, shape, fortran_order);
}

/** Load one .npy file from a contiguous buffer (entire .npy bytes, e.g. one ZIP entry). */
static cnpy::NpyArray load_npy_from_buffer(const unsigned char* buf, size_t len)
{
  if (len < 10) throw std::runtime_error("load_npy_from_buffer: buffer too small");
  if (static_cast<unsigned char>(buf[0]) != 0x93U || std::memcmp(buf + 1, "NUMPY", 5) != 0)
    throw std::runtime_error("load_npy_from_buffer: bad magic");
  uint16_t header_len = *reinterpret_cast<const uint16_t*>(buf + 8);
  if (10 + header_len > len) throw std::runtime_error("load_npy_from_buffer: truncated header");

  size_t              word_size = 0;
  std::vector<size_t> shape;
  bool                fortran_order = false;
  std::string         header(reinterpret_cast<const char*>(buf + 10), header_len);
  parse_npy_dict_string(header, word_size, shape, fortran_order);

  const size_t offset   = 10 + header_len;
  size_t       num_vals = 1;
  for (size_t i = 0; i < shape.size(); ++i) num_vals *= shape[i];
  if (offset + num_vals * word_size != len) {
    throw std::runtime_error("load_npy_from_buffer: size mismatch len=" + std::to_string(len)
                             + " expected_data_bytes=" + std::to_string(offset + num_vals * word_size));
  }

  cnpy::NpyArray arr(shape, word_size, fortran_order);
  memcpy(arr.data_holder->data(), buf + offset, num_vals * word_size);
  return arr;
}

cnpy::NpyArray cnpy::load_the_npy_file(FILE* fp)
{
  std::vector<size_t> shape;
  size_t              word_size;
  bool                fortran_order;
  cnpy::parse_npy_header(fp, word_size, shape, fortran_order);

  size_t num_vals = 1;
  for (size_t i = 0; i < shape.size(); i++) num_vals *= shape[i];

  cnpy::NpyArray arr(shape, word_size, fortran_order);
  size_t         nread = fread(arr.data_holder->data(), 1, num_vals * word_size, fp);
  if (nread != num_vals * word_size) throw std::runtime_error("load_the_npy_file: failed fread");

  return arr;
}

/** Inflate one ZIP entry's compressed bytes into a NpyArray (raw deflate, zlib window). */
static cnpy::NpyArray inflate_npz_entry_to_npy(std::vector<unsigned char> buffer_compr, uint32_t uncompr_bytes)
{
  const uInt                 compr_bytes = static_cast<uInt>(buffer_compr.size());
  std::vector<unsigned char> buffer_uncompr(uncompr_bytes);

  int      err;
  z_stream d_stream;

  d_stream.zalloc   = Z_NULL;
  d_stream.zfree    = Z_NULL;
  d_stream.opaque   = Z_NULL;
  d_stream.avail_in = 0;
  d_stream.next_in  = Z_NULL;
  err               = inflateInit2(&d_stream, -MAX_WBITS);
  if (err != Z_OK) throw std::runtime_error("load_the_npz_array: inflateInit2 failed");

  d_stream.avail_in  = compr_bytes;
  d_stream.next_in   = reinterpret_cast<Bytef*>(&buffer_compr[0]);
  d_stream.avail_out = static_cast<uInt>(uncompr_bytes);
  d_stream.next_out  = reinterpret_cast<Bytef*>(&buffer_uncompr[0]);

  err = inflate(&d_stream, Z_FINISH);
  if (err != Z_STREAM_END) throw std::runtime_error("load_the_npz_array: inflate failed");

  err = inflateEnd(&d_stream);
  if (err != Z_OK) throw std::runtime_error("load_the_npz_array: inflateEnd failed");

  std::vector<size_t> shape;
  size_t              word_size;
  bool                fortran_order;
  cnpy::parse_npy_header(&buffer_uncompr[0], word_size, shape, fortran_order);

  cnpy::NpyArray array(shape, word_size, fortran_order);

  size_t offset = 0;
  // get past the header to the actual data
  while (buffer_uncompr[offset] != 0x0A || buffer_uncompr[offset + 1] != 0x00) {
    offset++;
    if (offset > uncompr_bytes) throw std::runtime_error("load_the_npz_array: could not find end of header");
  }
  offset += 2;

  size_t num_bytes = array.num_bytes();
  if (num_bytes + offset > buffer_uncompr.size()) throw std::runtime_error("load_the_npz_array: data size mismatch");

  memcpy(array.data_holder->data(), &buffer_uncompr[offset], num_bytes);

  return array;
}

cnpy::NpyArray cnpy::load_the_npz_array(FILE* fp, uint32_t compr_bytes, uint32_t uncompr_bytes)
{
  std::vector<unsigned char> buffer_compr(compr_bytes);
  size_t                     nread = fread(&buffer_compr[0], 1, compr_bytes, fp);
  if (nread != compr_bytes) throw std::runtime_error("load_the_npz_array: failed fread");

  return inflate_npz_entry_to_npy(std::move(buffer_compr), uncompr_bytes);
}

/** NumPy .npz may use Zip64 in the local header: 32-bit sizes are 0xFFFFFFFF and real sizes live in
 *  extra field header 0x0001 (APPNOTE: uncompressed 64b first, then compressed 64b, for those that were FFFF). */
static void apply_zip64_extra_to_local_sizes(uint32_t& compr_u32, uint32_t& uncompr_u32, const unsigned char* extra, size_t extra_len)
{
  if (compr_u32 != 0xFFFFFFFFU && uncompr_u32 != 0xFFFFFFFFU) return;
  size_t i = 0;
  while (i + 4 <= extra_len) {
    uint16_t hid  = 0;
    uint16_t dlen = 0;
    std::memcpy(&hid, extra + i, sizeof(hid));
    std::memcpy(&dlen, extra + i + 2, sizeof(dlen));
    if (i + 4 + dlen > extra_len) break;
    if (hid == 0x0001 && dlen > 0) {
      const unsigned char* p   = extra + i + 4;
      size_t               off = 0;
      if (uncompr_u32 == 0xFFFFFFFFU) {
        if (off + 8 > dlen) throw std::runtime_error("npz_load: Zip64 extra truncated");
        uint64_t u64 = 0;
        std::memcpy(&u64, p + off, sizeof(u64));
        if (u64 > 0xFFFFFFFFULL) throw std::runtime_error("npz_load: Zip64 uncompressed size > 4GB (unsupported)");
        uncompr_u32 = static_cast<uint32_t>(u64);
        off += 8;
      }
      if (compr_u32 == 0xFFFFFFFFU) {
        if (off + 8 > dlen) throw std::runtime_error("npz_load: Zip64 extra truncated");
        uint64_t c64 = 0;
        std::memcpy(&c64, p + off, sizeof(c64));
        if (c64 > 0xFFFFFFFFULL) throw std::runtime_error("npz_load: Zip64 compressed size > 4GB (unsupported)");
        compr_u32 = static_cast<uint32_t>(c64);
        off += 8;
      }
      return;
    }
    i += 4 + dlen;
  }
  if (compr_u32 == 0xFFFFFFFFU || uncompr_u32 == 0xFFFFFFFFU) throw std::runtime_error("npz_load: missing Zip64 extra for 0xFFFFFFFF size fields");
}

/** Walk local file records in memory (avoids fseek/fread sync bugs in streaming ZIP parse). */
static cnpy::NpyArray npz_load_var_from_bytes(const unsigned char* data, size_t len, const std::string& varname, const std::string& fname)
{
  size_t pos = 0;
  while (pos + 30 <= len) {
    if (data[pos] != 0x50 || data[pos + 1] != 0x4b) break;
    if (data[pos + 2] != 0x03 || data[pos + 3] != 0x04) break;

    uint16_t compr_method    = *reinterpret_cast<const uint16_t*>(data + pos + 8);
    uint32_t compr_bytes     = *reinterpret_cast<const uint32_t*>(data + pos + 18);
    uint32_t uncompr_bytes   = *reinterpret_cast<const uint32_t*>(data + pos + 22);
    uint16_t name_len        = *reinterpret_cast<const uint16_t*>(data + pos + 26);
    uint16_t extra_field_len = *reinterpret_cast<const uint16_t*>(data + pos + 28);

    size_t name_start = pos + 30;
    if (name_len < 4 || name_start + name_len > len) throw std::runtime_error("npz_load: corrupt zip (truncated header) in " + fname);
    const unsigned char* extra_ptr = data + name_start + name_len;
    if (name_start + name_len + extra_field_len > len) throw std::runtime_error("npz_load: corrupt zip (truncated extra) in " + fname);
    apply_zip64_extra_to_local_sizes(compr_bytes, uncompr_bytes, extra_ptr, extra_field_len);

    size_t      data_start = name_start + name_len + extra_field_len;
    std::string entry_name(reinterpret_cast<const char*>(data + name_start), name_len);
    std::string vname = entry_name.substr(0, entry_name.size() - 4);

    const size_t payload_len = (compr_method == 0) ? static_cast<size_t>(uncompr_bytes) : static_cast<size_t>(compr_bytes);
    if (data_start > len || payload_len > len - data_start) throw std::runtime_error("npz_load: corrupt zip entry extends past eof in " + fname);

    if (vname == varname) {
      if (compr_method == 0) {
        return load_npy_from_buffer(data + data_start, payload_len);
      }
      return inflate_npz_entry_to_npy(std::vector<unsigned char>(data + data_start, data + data_start + payload_len), uncompr_bytes);
    }
    pos = data_start + payload_len;
  }
  throw std::runtime_error("npz_load: Variable name " + varname + " not found in " + fname);
}

cnpy::npz_t cnpy::npz_load(std::string fname)
{
  FILE* fp = fopen(fname.c_str(), "rb");

  if (!fp) {
    throw std::runtime_error("npz_load: Error! Unable to open file " + fname);
  }

  cnpy::npz_t arrays;

  while (1) {
    std::vector<char> local_header(30);
    size_t            headerres = fread(&local_header[0], sizeof(char), 30, fp);
    if (headerres != 30) throw std::runtime_error("npz_load: failed fread");

    // if we've reached the global header, stop reading
    if (local_header[2] != 0x03 || local_header[3] != 0x04) break;

    // read in the variable name
    uint16_t    name_len = *reinterpret_cast<uint16_t*>(&local_header[26]);
    std::string varname(name_len, ' ');
    size_t      varname_res = fread(&varname[0], sizeof(char), name_len, fp);
    if (varname_res != name_len) throw std::runtime_error("npz_load: failed fread");

    // erase the lagging .npy
    varname.erase(varname.end() - 4, varname.end());

    uint16_t compr_method  = *reinterpret_cast<uint16_t*>(&local_header[8]);
    uint32_t compr_bytes   = *reinterpret_cast<uint32_t*>(&local_header[18]);
    uint32_t uncompr_bytes = *reinterpret_cast<uint32_t*>(&local_header[22]);

    // read in the extra field (NumPy may use Zip64: 0xFFFFFFFF sizes + extra 0x0001)
    uint16_t extra_field_len = *reinterpret_cast<uint16_t*>(&local_header[28]);
    if (extra_field_len > 0) {
      std::vector<char> buff(extra_field_len);
      size_t            extrares = fread(&buff[0], sizeof(char), extra_field_len, fp);
      if (extrares != extra_field_len) throw std::runtime_error("npz_load: failed fread");
      apply_zip64_extra_to_local_sizes(compr_bytes, uncompr_bytes, reinterpret_cast<const unsigned char*>(&buff[0]), extra_field_len);
    }

    if (compr_method == 0) {
      std::vector<unsigned char> buf(uncompr_bytes);
      size_t                     payload = fread(buf.data(), 1, uncompr_bytes, fp);
      if (payload != uncompr_bytes) throw std::runtime_error("npz_load: failed fread entry payload");
      arrays[varname] = load_npy_from_buffer(buf.data(), buf.size());
    } else {
      arrays[varname] = load_the_npz_array(fp, compr_bytes, uncompr_bytes);
    }
  }

  fclose(fp);
  return arrays;
}

cnpy::NpyArray cnpy::npz_load(std::string fname, std::string varname)
{
  std::ifstream ifs(fname, std::ios::binary | std::ios::ate);
  if (!ifs) throw std::runtime_error("npz_load: Unable to open file " + fname);

  const std::streamoff sz_off = ifs.tellg();
  if (sz_off < 0) throw std::runtime_error("npz_load: Unable to determine file size for " + fname);
  const size_t sz = static_cast<size_t>(sz_off);
  ifs.seekg(0);
  std::vector<unsigned char> whole(sz);
  if (!ifs.read(reinterpret_cast<char*>(whole.data()), static_cast<std::streamsize>(sz)))
    throw std::runtime_error("npz_load: failed to read entire file " + fname + " (expected " + std::to_string(sz) + " bytes)");

  return npz_load_var_from_bytes(whole.data(), whole.size(), varname, fname);
}

cnpy::NpyArray cnpy::npy_load(std::string fname)
{
  FILE* fp = fopen(fname.c_str(), "rb");

  if (!fp) throw std::runtime_error("npy_load: Unable to open file " + fname);

  NpyArray arr = load_the_npy_file(fp);

  fclose(fp);
  return arr;
}

void cnpy::parse_zip_footer(FILE* fp, uint16_t& nrecs, size_t& global_header_size, size_t& global_header_offset)
{
  std::vector<char> footer(22);
  fseek(fp, -22, SEEK_END);
  size_t res = fread(&footer[0], sizeof(char), 22, fp);
  if (res != 22) throw std::runtime_error("parse_zip_footer: failed fread");

  uint16_t disk_no         = *reinterpret_cast<uint16_t*>(&footer[4]);
  uint16_t disk_with_start = *reinterpret_cast<uint16_t*>(&footer[6]);
  uint16_t disk_nrecs      = *reinterpret_cast<uint16_t*>(&footer[8]);
  nrecs                    = *reinterpret_cast<uint16_t*>(&footer[10]);
  global_header_size       = *reinterpret_cast<uint32_t*>(&footer[12]);
  global_header_offset     = *reinterpret_cast<uint32_t*>(&footer[16]);
  uint16_t comment_len     = *reinterpret_cast<uint16_t*>(&footer[20]);

  assert(disk_no == 0);
  assert(disk_with_start == 0);
  assert(disk_nrecs == nrecs);
}

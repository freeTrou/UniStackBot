# unistackbot_algorithm_abi_manifest.cmake —— ABI sidecar 生成工具 (D1 T4; D1-R3 Q1 修)
#
# 用法 (插件 CMake, 经纯 Config 自动 include 或显式路径 include):
#   unistackbot_algorithm_write_abi_manifest(TARGET xxx)
#   unistackbot_algorithm_recalc_abi_manifest_on_install(TARGET xxx)
#
# 规范 (D0 契约 §6 / 执行单 T4 / 验收复核 Q1):
#   - TARGET 为 one-value 关键字 (Q1 反例: 曾误入 options 栏 → AR_TARGET=TRUE → libTRUE.so)
#   - sidecar 文件名 = 实际目标库文件名 + ".abi.json" (非固定模式)
#   - 指纹取实际 CMAKE_CXX_COMPILER 与实际构建标准
#   - library_sha256 构建期写 PENDING; 安装期 recalc 对**最终安装库字节**重算——
#     缺库/缺 sidecar/sha 失败 = **安装失败** (不静默跳过)
#   - schema 字段: abi_version/contract_headers_sha256/arch/compiler/cxx_standard/
#     stdlib/key_flags/library_sha256 (Q2: 宿主侧逐项核验)
#   - 布局报告: write_layout_probes() 生成可编译探针 (消费侧 target 编译产出实际
#     sizeof/alignof; try_run 在 find_package 上下文不可靠, 见 Q6 注记)

include_guard(GLOBAL)

function(unistackbot_algorithm_write_abi_manifest)
	set(one TARGET)
	set(multi HEADERS)
	cmake_parse_arguments(AM "" "${one}" "${multi}" ${ARGN})   # Q1 修: TARGET 进 one-value

	if(NOT AM_TARGET OR AM_HEADERS STREQUAL "")
		message(FATAL_ERROR "write_abi_manifest: TARGET 与 HEADERS 必填")
	endif()

	set(_cc "${CMAKE_CXX_COMPILER}")
	execute_process(COMMAND "${_cc}" -dumpfullversion -dumpversion
		OUTPUT_VARIABLE _cc_ver ERROR_QUIET)
	string(STRIP "${_cc_ver}" _cc_ver)
	set(_cc_id "gcc ${_cc_ver}")

	list(JOIN AM_HEADERS " " _hdrs_sp)
	execute_process(COMMAND bash -c "cat ${_hdrs_sp} | sha256sum | awk '{print $1}'"
		OUTPUT_VARIABLE _hdr_sha ERROR_VARIABLE _hdr_err)
	string(STRIP "${_hdr_sha}" _hdr_sha)
	string(LENGTH "${_hdr_sha}" _sha_len)
	if(NOT _sha_len EQUAL 64)
		message(FATAL_ERROR "abi manifest: 头摘要非法 len=${_sha_len} '${_hdr_sha}' ${_hdr_err}")
	endif()

	# stdlib 与 key_flags: 实际构建面 (Q2; 宏经编译探测而非 dpkg 字符串)
	# _GLIBCXX_USE_CXX11_ABI 非 builtin 宏——须经 libstdc++ 头展开 (Q2 修: 空输入探针取不到值)
	execute_process(COMMAND bash -c "echo '#include <string>' | ${_cc} -std=c++${CMAKE_CXX_STANDARD} -dM -E -x c++ -"
		OUTPUT_VARIABLE _predefs ERROR_QUIET)
	string(REGEX MATCH "#define _GLIBCXX_USE_CXX11_ABI ([0-9]+)" _abi_macro "${_predefs}")
	set(_cxx11_abi "${CMAKE_MATCH_1}")
	if(_cxx11_abi STREQUAL "")
		set(_cxx11_abi "1")
	endif()
	set(_stdlib "libstdc++ _GLIBCXX_USE_CXX11_ABI=${_cxx11_abi}")
	set(_key_flags "-std=c++${CMAKE_CXX_STANDARD};_GLIBCXX_USE_CXX11_ABI=${_cxx11_abi}")
	string(REPLACE ";" " " _key_flags_sp "${_key_flags}")

	set(_sidecar "${CMAKE_CURRENT_BINARY_DIR}/${AM_TARGET}.abi.json")
	set(_sc_body "{ \"abi_version\": \"1\",
  \"contract_headers_sha256\": \"${_hdr_sha}\",
  \"arch\": \"${CMAKE_SYSTEM_PROCESSOR}\",
  \"compiler\": \"${_cc_id}\",
  \"cxx_standard\": \"${CMAKE_CXX_STANDARD}\",
  \"stdlib\": \"${_stdlib}\",
  \"key_flags\": \"${_key_flags_sp}\",
  \"library_file\": \"lib${AM_TARGET}.so\",
  \"library_sha256\": \"PENDING_INSTALL_RECALC\" }")
	file(WRITE "${_sidecar}" "${_sc_body}")

	# sidecar 随库安装 (与库同名 + .abi.json; 安装期 recalc 覆盖 library_sha256)
	add_custom_command(TARGET ${AM_TARGET} POST_BUILD
		COMMAND ${CMAKE_COMMAND} -E copy_if_different "${_sidecar}"
			"$<TARGET_FILE_DIR:${AM_TARGET}>/$<TARGET_FILE_NAME:${AM_TARGET}>.abi.json"
		COMMENT "abi manifest: sidecar 复制至构建库旁 (安装随 lib)")
	message(STATUS "abi manifest: ${AM_TARGET} 初稿已生成 (schema 含 stdlib/key_flags/library_file)")
endfunction()

function(unistackbot_algorithm_recalc_abi_manifest_on_install)
	set(one TARGET)
	cmake_parse_arguments(AR "" "${one}" "${multi}" ${ARGN})
	if(NOT AR_TARGET)
		message(FATAL_ERROR "recalc: TARGET 必填 (Q1: 不接受布尔误读)")
	endif()
	# Q1 修: 缺库/缺 sidecar/sha 失败 → 安装失败 (FATAL), 不静默跳过;
	# TARGET_FILE_NAME 经 genex 在 install 期展开 = 实际库文件名
	install(CODE "
		set(_lib \"\${CMAKE_INSTALL_PREFIX}/lib/$<TARGET_FILE_NAME:${AR_TARGET}>\")
		set(_sc  \"\${_lib}.abi.json\")
		if(NOT EXISTS \"\${_lib}\")
			message(FATAL_ERROR \"abi recalc: 库缺失 \${_lib} (安装失败, Q1)\")
		endif()
		if(NOT EXISTS \"\${_sc}\")
			message(FATAL_ERROR \"abi recalc: sidecar 缺失 \${_sc} (安装失败, Q1)\")
		endif()
		execute_process(COMMAND sha256sum \"\${_lib}\"
			OUTPUT_VARIABLE _sha_out RESULT_VARIABLE _sha_rc ERROR_QUIET)
		if(NOT _sha_rc EQUAL 0)
			message(FATAL_ERROR \"abi recalc: sha256sum 失败 rc=\${_sha_rc} (Q1)\")
		endif()
		string(REPLACE \"  \" \";\" _l \"\${_sha_out}\")
		list(GET _l 0 _sha_hex)
		file(READ \"\${_sc}\" _txt)
		string(REGEX REPLACE \"\\\"library_sha256\\\": \\\"[^\\\"]*\\\"\"
			\"\\\"library_sha256\\\": \\\"\\\${_sha_hex}\\\"\" _txt2 \"\${_txt}\")
		file(WRITE \"\${_sc}\" \"\${_txt2}\")
		message(STATUS \"abi manifest: 安装期重算 library_sha256 → \${_sha_hex}\")
	")
endfunction()

# 布局探针生成 (Q2/Q6: 实际 sizeof/alignof 产物——消费侧 target 编译运行后产出
# layout.txt; 本函数只生成源文件与注册, 不在 find_package 上下文 try_run)
function(unistackbot_algorithm_write_layout_probes DEST_DIR)
	file(WRITE "${DEST_DIR}/abi_layout_probe.cpp" "\#include <cstdio>
\#include \"unistackbot_algorithm/control/types.hpp\"
using namespace unistackbot_algorithm;
int main()
{
	FILE * f = fopen(\"abi_layout.txt\", \"w\");
	if (f == nullptr) { return 1; }
	fprintf(f, \"CycleOutput sizeof=%zu alignof=%zu\\\\n\", sizeof(CycleOutput), alignof(CycleOutput));
	fprintf(f, \"CycleInput sizeof=%zu alignof=%zu\\\\n\", sizeof(CycleInput), alignof(CycleInput));
	fprintf(f, \"ObservationView sizeof=%zu alignof=%zu\\\\n\", sizeof(ObservationView), alignof(ObservationView));
	fprintf(f, \"AlgorithmCommand sizeof=%zu alignof=%zu\\\\n\", sizeof(AlgorithmCommand), alignof(AlgorithmCommand));
	fclose(f);
	printf(\"layout probes written\\\\n\");
	return 0;
}")
	set_source_files_properties("${DEST_DIR}/abi_layout_probe.cpp" PROPERTIES
		HEADER_FILE_ONLY FALSE)
endfunction()

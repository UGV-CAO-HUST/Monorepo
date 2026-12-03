"""Report DLLs imported by bundled PE files that are neither bundled nor part of Windows."""
import os, sys, pefile, collections
root = sys.argv[1]
have = collections.defaultdict(set)
pes = []
for d, _, fs in os.walk(root):
    for f in fs:
        if f.lower().endswith((".dll", ".pyd", ".exe")):
            have[f.lower()].add(d); pes.append(os.path.join(d, f))
SYSTEM = {x.lower() for x in """kernel32.dll user32.dll gdi32.dll advapi32.dll shell32.dll ole32.dll oleaut32.dll ws2_32.dll
winmm.dll version.dll crypt32.dll bcrypt.dll comdlg32.dll imm32.dll uxtheme.dll dwmapi.dll shlwapi.dll ntdll.dll iphlpapi.dll
netapi32.dll userenv.dll winspool.drv mpr.dll d3d11.dll d3d12.dll dxgi.dll d3d9.dll dwrite.dll d2d1.dll authz.dll secur32.dll
rpcrt4.dll setupapi.dll cfgmgr32.dll dbghelp.dll psapi.dll opengl32.dll glu32.dll wtsapi32.dll shcore.dll comctl32.dll
api-ms-win-core-synch-l1-2-0.dll dnsapi.dll wintrust.dll ncrypt.dll msvcrt.dll powrprof.dll hid.dll dxcore.dll d3dcompiler_47.dll
mswsock.dll winhttp.dll wldap32.dll normaliz.dll usp10.dll propsys.dll dcomp.dll uiautomationcore.dll ntdll.dll cabinet.dll
api-ms-win-shcore-scaling-l1-1-1.dll winusb.dll sspicli.dll
mscms.dll msi.dll imagehlp.dll icuuc.dll icuin.dll xinput1_4.dll xinput1_3.dll xinput9_1_0.dll""".split()}
missing = collections.Counter()
for p in pes:
    try:
        pe = pefile.PE(p, fast_load=True); pe.parse_data_directories(directories=[pefile.DIRECTORY_ENTRY['IMAGE_DIRECTORY_ENTRY_IMPORT'], pefile.DIRECTORY_ENTRY['IMAGE_DIRECTORY_ENTRY_DELAY_IMPORT']])
    except Exception as e:
        continue
    for attr in ("DIRECTORY_ENTRY_IMPORT", "DIRECTORY_ENTRY_DELAY_IMPORT"):
        for e in getattr(pe, attr, []):
            n = e.dll.decode().lower()
            if n in SYSTEM or n.startswith(("api-ms-", "ext-ms-")): continue
            if n not in have: missing[(n, os.path.relpath(p, root))] += 1
for (n, p), _ in sorted(missing.items()):
    print("MISSING", n, "<-", p)
print("checked", len(pes), "PE files;", len(missing), "unresolved imports")
sys.exit(1 if missing else 0)

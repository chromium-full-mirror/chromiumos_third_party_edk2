/** @file
  PCI enumerator that adopts the coreboot 0x004d assignment table.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include "PciHandoff.h"

#ifndef PCI_EXPANSION_ROM_BASE_ENABLE
#define PCI_EXPANSION_ROM_BASE_ENABLE         BIT0
#define PCI_EXPANSION_ROM_BASE_ADDRESS_MASK   0xFFFFF800
#endif

#define PCI_HANDOFF_MAX_PATH_DEPTH  16

STATIC EFI_DRIVER_BINDING_PROTOCOL  mPciHandoffDriverBinding = {
  PciHandoffSupported,
  PciHandoffStart,
  PciHandoffStop,
  0xa,
  NULL,
  NULL
};

STATIC BOOLEAN  mVerified = FALSE;

STATIC
UINT64
PciAddr (
  IN UINT16  Segment,
  IN UINT8   Bus,
  IN UINT8   DevFn,
  IN UINTN   Register
  )
{
  return PCI_SEGMENT_LIB_ADDRESS (Segment, Bus, DevFn >> 3, DevFn & 7, Register);
}

STATIC
BOOLEAN
FunctionInTable (
  IN struct cb_pci_function  *Functions,
  IN UINT32                  Count,
  IN UINT16                  Segment,
  IN UINT8                   Bus,
  IN UINT8                   DevFn
  )
{
  UINT32  Index;

  for (Index = 0; Index < Count; Index++) {
    if ((Functions[Index].segment == Segment) &&
        (Functions[Index].bus == Bus) &&
        (Functions[Index].devfn == DevFn))
    {
      return TRUE;
    }
  }

  return FALSE;
}

STATIC
EFI_STATUS
ReadBarBase (
  IN  UINT64              Address,
  IN  struct cb_pci_bar   *Bar,
  OUT UINT64              *Base
  )
{
  UINT32  Low;
  UINT32  High;

  Low = PciSegmentRead32 (Address);
  if ((Bar->flags & CB_PCI_BAR_IO) != 0) {
    *Base = Low & ~0x3u;
    return EFI_SUCCESS;
  }

  *Base = Low & ~0xFu;
  if ((Bar->flags & CB_PCI_BAR_MEM64) != 0) {
    High  = PciSegmentRead32 (Address + 4);
    *Base |= LShiftU64 (High, 32);
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
VerifyFunction (
  IN struct cb_pci_function  *Func
  )
{
  UINT64  Address;
  UINT16  Vendor;
  UINT16  Device;
  UINT8   Header;
  UINTN   Index;
  UINT64  LiveBase;
  UINT32  RomBar;
  UINT8   Primary;
  UINT8   Secondary;
  UINT8   Subordinate;

  Address = PciAddr (Func->segment, Func->bus, Func->devfn, 0);
  Vendor  = PciSegmentRead16 (Address);
  Device  = PciSegmentRead16 (Address + 2);
  Header  = PciSegmentRead8 (Address + PCI_HEADER_TYPE_OFFSET) & 0x7F;
  if ((Vendor == 0xFFFF) || (Vendor != Func->vendor) || (Device != Func->device)) {
    DEBUG ((
      DEBUG_ERROR,
      "PCI handoff missing %02x:%02x.%x expected %04x:%04x got %04x:%04x\n",
      Func->bus,
      Func->devfn >> 3,
      Func->devfn & 7,
      Func->vendor,
      Func->device,
      Vendor,
      Device
      ));
    return EFI_DEVICE_ERROR;
  }

  if (Header != Func->header_type) {
    DEBUG ((DEBUG_ERROR, "PCI handoff header mismatch at %02x:%02x.%x\n", Func->bus, Func->devfn >> 3, Func->devfn & 7));
    return EFI_DEVICE_ERROR;
  }

  for (Index = 0; Index < CB_PCI_HANDOFF_MAX_BARS; Index++) {
    if ((Func->bar[Index].flags & CB_PCI_BAR_IMPLEMENTED) == 0) {
      continue;
    }

    ReadBarBase (PciAddr (Func->segment, Func->bus, Func->devfn, PCI_BASE_ADDRESSREG_OFFSET + (Index * 4)), &Func->bar[Index], &LiveBase);
    if (LiveBase != Func->bar[Index].base) {
      DEBUG ((
        DEBUG_ERROR,
        "PCI handoff BAR%u mismatch at %02x:%02x.%x table 0x%lx live 0x%lx\n",
        Index,
        Func->bus,
        Func->devfn >> 3,
        Func->devfn & 7,
        Func->bar[Index].base,
        LiveBase
        ));
      return EFI_DEVICE_ERROR;
    }

    if ((Func->bar[Index].flags & CB_PCI_BAR_MEM64) != 0) {
      Index++;
    }
  }

  if ((Func->rom.flags & CB_PCI_BAR_IMPLEMENTED) != 0) {
    RomBar = PciSegmentRead32 (
               PciAddr (
                 Func->segment,
                 Func->bus,
                 Func->devfn,
                 (Header == HEADER_TYPE_PCI_TO_PCI_BRIDGE) ? PCI_BRIDGE_ROMBAR : PCI_EXPANSION_ROM_BASE
                 )
               );
    if ((RomBar & PCI_EXPANSION_ROM_BASE_ADDRESS_MASK) != (Func->rom.base & PCI_EXPANSION_ROM_BASE_ADDRESS_MASK)) {
      DEBUG ((DEBUG_ERROR, "PCI handoff ROM BAR mismatch at %02x:%02x.%x\n", Func->bus, Func->devfn >> 3, Func->devfn & 7));
      return EFI_DEVICE_ERROR;
    }
  }

  if (Header == HEADER_TYPE_PCI_TO_PCI_BRIDGE) {
    Primary     = PciSegmentRead8 (Address + PCI_BRIDGE_PRIMARY_BUS_REGISTER_OFFSET);
    Secondary   = PciSegmentRead8 (Address + PCI_BRIDGE_SECONDARY_BUS_REGISTER_OFFSET);
    Subordinate = PciSegmentRead8 (Address + PCI_BRIDGE_SUBORDINATE_BUS_REGISTER_OFFSET);
    if (Func->vf_bus_end > Subordinate) {
      DEBUG ((
        DEBUG_ERROR,
        "PCI handoff VF bus end %u exceeds subordinate %u at %02x:%02x.%x\n",
        Func->vf_bus_end,
        Subordinate,
        Func->bus,
        Func->devfn >> 3,
        Func->devfn & 7
        ));
      return EFI_DEVICE_ERROR;
    }

    if ((Primary != Func->bus) && (Secondary == 0)) {
      return EFI_DEVICE_ERROR;
    }
  }

  return EFI_SUCCESS;
}

STATIC
UINT16
FindPcieCap (
  IN UINT64  Address,
  IN UINT8   CapId
  )
{
  UINT8  Ptr;
  UINT8  Id;
  UINTN  Guard;

  if ((PciSegmentRead16 (Address + PCI_PRIMARY_STATUS_OFFSET) & EFI_PCI_STATUS_CAPABILITY) == 0) {
    return 0;
  }

  Ptr = PciSegmentRead8 (Address + PCI_CAPBILITY_POINTER_OFFSET);
  for (Guard = 0; (Ptr >= 0x40) && (Guard < 48); Guard++) {
    Id = PciSegmentRead8 (Address + Ptr);
    if (Id == CapId) {
      return Ptr;
    }

    Ptr = PciSegmentRead8 (Address + Ptr + 1);
  }

  return 0;
}

STATIC
UINT16
FindExtendedCap (
  IN UINT64  Address,
  IN UINT16  CapId
  )
{
  UINT32  Header;
  UINT16  Offset;
  UINTN   Guard;

  Offset = 0x100;
  for (Guard = 0; (Offset >= 0x100) && (Guard < 64); Guard++) {
    Header = PciSegmentRead32 (Address + Offset);
    if ((Header == 0) || (Header == 0xFFFFFFFF)) {
      return 0;
    }

    if ((Header & 0xFFFF) == CapId) {
      return Offset;
    }

    Offset = (Header >> 20) & 0xFFC;
  }

  return 0;
}

STATIC
VOID
PrepareSriov (
  IN struct cb_pci_function  *Func
  )
{
  UINT64  Address;
  UINT16  Sriov;
  UINT16  Ari;
  UINT16  Control;
  UINT32  Supported;
  UINT32  PageSize;

  if (!PcdGetBool (PcdSrIovSupport) || (Func->sriov_cap == 0)) {
    return;
  }

  Address = PciAddr (Func->segment, Func->bus, Func->devfn, 0);
  Sriov   = Func->sriov_cap;
  Ari     = FindExtendedCap (Address, EFI_PCIE_CAPABILITY_ID_ARI);
  if (PcdGetBool (PcdAriSupport) && (Ari != 0)) {
    Control  = PciSegmentRead16 (Address + Sriov + EFI_PCIE_CAPABILITY_ID_SRIOV_CONTROL);
    Control |= EFI_PCIE_CAPABILITY_ID_SRIOV_CONTROL_ARI_HIERARCHY;
    PciSegmentWrite16 (Address + Sriov + EFI_PCIE_CAPABILITY_ID_SRIOV_CONTROL, Control);
  }

  Supported = PciSegmentRead32 (Address + Sriov + EFI_PCIE_CAPABILITY_ID_SRIOV_SUPPORTED_PAGE_SIZE);
  PageSize  = PcdGet32 (PcdSrIovSystemPageSize) & Supported;
  if (PageSize != 0) {
    PciSegmentWrite32 (Address + Sriov + EFI_PCIE_CAPABILITY_ID_SRIOV_SYSTEM_PAGE_SIZE, PageSize);
  }
}

STATIC
BOOLEAN
DownstreamDeviceHasAri (
  IN struct cb_pci_function  *Bridge
  )
{
  UINT8   Secondary;
  UINT64  Address;
  UINT16  Vendor;

  Secondary = PciSegmentRead8 (
                PciAddr (
                  Bridge->segment,
                  Bridge->bus,
                  Bridge->devfn,
                  PCI_BRIDGE_SECONDARY_BUS_REGISTER_OFFSET
                  )
                );
  Address = PciAddr (Bridge->segment, Secondary, 0, 0);
  Vendor  = PciSegmentRead16 (Address);
  if (Vendor == 0xFFFF) {
    return FALSE;
  }

  return FindExtendedCap (Address, EFI_PCIE_CAPABILITY_ID_ARI) != 0;
}

STATIC
VOID
PrepareBridgeAri (
  IN struct cb_pci_function  *Func
  )
{
  UINT64                   Address;
  UINT16                   Pcie;
  PCI_REG_PCIE_CAPABILITY  Capability;
  UINT32                   DevCap2;
  UINT16                   DevCtl2;

  if (!PcdGetBool (PcdAriSupport) || (Func->header_type != HEADER_TYPE_PCI_TO_PCI_BRIDGE)) {
    return;
  }

  Address = PciAddr (Func->segment, Func->bus, Func->devfn, 0);
  Pcie    = FindPcieCap (Address, EFI_PCI_CAPABILITY_ID_PCIEXP);
  if (Pcie == 0) {
    return;
  }

  Capability.Uint16 = PciSegmentRead16 (Address + Pcie + 2);
  if ((Capability.Bits.Version < PCI_EXPRESS_CAPABILITY_VER2) ||
      ((Capability.Bits.DevicePortType != PCIE_DEVICE_PORT_TYPE_ROOT_PORT) &&
       (Capability.Bits.DevicePortType != PCIE_DEVICE_PORT_TYPE_DOWNSTREAM_PORT)))
  {
    return;
  }

  DevCap2 = PciSegmentRead32 (Address + Pcie + EFI_PCIE_CAPABILITY_DEVICE_CAPABILITIES_2_OFFSET);
  if ((DevCap2 & EFI_PCIE_CAPABILITY_DEVICE_CAPABILITIES_2_ARI_FORWARDING) == 0) {
    return;
  }

  if (!DownstreamDeviceHasAri (Func)) {
    return;
  }

  DevCtl2  = PciSegmentRead16 (Address + Pcie + EFI_PCIE_CAPABILITY_DEVICE_CONTROL_2_OFFSET);
  DevCtl2 |= EFI_PCIE_CAPABILITY_DEVICE_CONTROL_2_ARI_FORWARDING;
  PciSegmentWrite16 (Address + Pcie + EFI_PCIE_CAPABILITY_DEVICE_CONTROL_2_OFFSET, DevCtl2);
}

STATIC
EFI_STATUS
LoadOptionRom (
  IN PCI_HANDOFF_DEVICE      *Dev,
  IN struct cb_pci_function  *Func
  )
{
  UINT64  Address;
  UINT32  RomBar;
  UINTN   RomOffset;
  UINT8   Indicator;
  UINT16  PcirOffset;
  UINT32  Pcir;
  UINT32  ImageLength;
  UINT8   *Buffer;
  UINTN   Total;
  UINTN   RomSize;

  if (!PcdGetBool (PcdPciHandoffLoadOptionRoms) ||
      ((Func->rom.flags & CB_PCI_BAR_IMPLEMENTED) == 0) ||
      (Func->rom.base == 0) ||
      (Func->rom.size == 0))
  {
    return EFI_SUCCESS;
  }

  RomSize   = (UINTN)Func->rom.size;
  RomOffset = (Func->header_type == HEADER_TYPE_PCI_TO_PCI_BRIDGE) ?
              PCI_BRIDGE_ROMBAR : PCI_EXPANSION_ROM_BASE;
  Address = PciAddr (Func->segment, Func->bus, Func->devfn, 0);
  RomBar  = PciSegmentRead32 (Address + RomOffset);
  PciSegmentWrite32 (Address + RomOffset, RomBar | PCI_EXPANSION_ROM_BASE_ENABLE);

  Buffer = AllocatePool (RomSize);
  if (Buffer == NULL) {
    PciSegmentWrite32 (Address + RomOffset, RomBar & ~PCI_EXPANSION_ROM_BASE_ENABLE);
    return EFI_OUT_OF_RESOURCES;
  }

  CopyMem (Buffer, (VOID *)(UINTN)Func->rom.base, RomSize);
  PciSegmentWrite32 (Address + RomOffset, RomBar & ~PCI_EXPANSION_ROM_BASE_ENABLE);

  Total = 0;
  while ((Total + 0x1A) <= RomSize) {
    if ((Buffer[Total] != 0x55) || (Buffer[Total + 1] != 0xAA)) {
      break;
    }

    PcirOffset = *(UINT16 *)(Buffer + Total + 0x18);
    if ((Total + PcirOffset + 0x16) > RomSize) {
      break;
    }

    Pcir = *(UINT32 *)(Buffer + Total + PcirOffset);
    if (Pcir != SIGNATURE_32 ('P', 'C', 'I', 'R')) {
      break;
    }

    ImageLength = *(UINT16 *)(Buffer + Total + PcirOffset + 0x10) * 512;
    if ((ImageLength == 0) || ((Total + ImageLength) > RomSize)) {
      break;
    }

    Indicator = Buffer[Total + PcirOffset + 0x15];
    Total    += ImageLength;
    if ((Indicator & 0x80) != 0) {
      break;
    }
  }

  if (Total == 0) {
    FreePool (Buffer);
    return EFI_SUCCESS;
  }

  Dev->RomImage = Buffer;
  Dev->RomSize  = Total;
  return EFI_SUCCESS;
}

STATIC
struct cb_pci_function *
FindBridgeForSecondary (
  IN struct cb_pci_function  *Functions,
  IN UINT32                  Count,
  IN UINT16                  Segment,
  IN UINT8                   Secondary
  )
{
  UINT32  Index;
  UINT8   LiveSecondary;

  for (Index = 0; Index < Count; Index++) {
    if ((Functions[Index].segment != Segment) ||
        (Functions[Index].header_type != HEADER_TYPE_PCI_TO_PCI_BRIDGE))
    {
      continue;
    }

    LiveSecondary = PciSegmentRead8 (
                      PciAddr (
                        Functions[Index].segment,
                        Functions[Index].bus,
                        Functions[Index].devfn,
                        PCI_BRIDGE_SECONDARY_BUS_REGISTER_OFFSET
                        )
                      );
    if (LiveSecondary == Secondary) {
      return &Functions[Index];
    }
  }

  return NULL;
}

STATIC
EFI_STATUS
GetRootBusStart (
  IN  struct cb_pci_root  *Roots,
  IN  UINT32              RootCount,
  IN  UINT16              Segment,
  OUT UINT8               *BusStart
  )
{
  UINT32  Index;

  for (Index = 0; Index < RootCount; Index++) {
    if (Roots[Index].segment == Segment) {
      *BusStart = Roots[Index].bus_start;
      return EFI_SUCCESS;
    }
  }

  return EFI_NOT_FOUND;
}

STATIC
EFI_DEVICE_PATH_PROTOCOL *
CreateDevicePath (
  IN EFI_DEVICE_PATH_PROTOCOL  *RootPath,
  IN struct cb_pci_root        *Roots,
  IN UINT32                    RootCount,
  IN struct cb_pci_function    *Functions,
  IN UINT32                    FunctionCount,
  IN struct cb_pci_function    *Func
  )
{
  PCI_DEVICE_PATH           Node;
  EFI_DEVICE_PATH_PROTOCOL  *Path;
  EFI_DEVICE_PATH_PROTOCOL  *Next;
  struct cb_pci_function    *Stack[PCI_HANDOFF_MAX_PATH_DEPTH];
  struct cb_pci_function    *Parent;
  UINT8                     RootBus;
  UINT8                     Bus;
  UINTN                     Depth;
  UINTN                     Index;

  if (EFI_ERROR (GetRootBusStart (Roots, RootCount, Func->segment, &RootBus))) {
    return NULL;
  }

  Depth = 0;
  Bus   = Func->bus;
  while (Bus != RootBus) {
    if (Depth >= PCI_HANDOFF_MAX_PATH_DEPTH) {
      return NULL;
    }

    Parent = FindBridgeForSecondary (Functions, FunctionCount, Func->segment, Bus);
    if (Parent == NULL) {
      DEBUG ((
        DEBUG_ERROR,
        "PCI handoff has no parent bridge for %02x:%02x.%x\n",
        Func->bus,
        Func->devfn >> 3,
        Func->devfn & 7
        ));
      return NULL;
    }

    Stack[Depth++] = Parent;
    Bus            = Parent->bus;
  }

  Path = RootPath;
  Node.Header.Type    = HARDWARE_DEVICE_PATH;
  Node.Header.SubType = HW_PCI_DP;
  SetDevicePathNodeLength (&Node.Header, sizeof (Node));

  for (Index = Depth; Index > 0; Index--) {
    Node.Device   = Stack[Index - 1]->devfn >> 3;
    Node.Function = Stack[Index - 1]->devfn & 7;
    Next          = AppendDevicePathNode (Path, &Node.Header);
    if (Path != RootPath) {
      FreePool (Path);
    }

    if (Next == NULL) {
      return NULL;
    }

    Path = Next;
  }

  Node.Device   = Func->devfn >> 3;
  Node.Function = Func->devfn & 7;
  Next          = AppendDevicePathNode (Path, &Node.Header);
  if (Path != RootPath) {
    FreePool (Path);
  }

  return Next;
}

STATIC
EFI_STATUS
GetHandoffHob (
  OUT PCI_RESOURCE_HANDOFF_HOB  **Hob,
  OUT struct cb_pci_root        **Roots,
  OUT struct cb_pci_function    **Functions
  )
{
  EFI_HOB_GUID_TYPE         *GuidHob;
  PCI_RESOURCE_HANDOFF_HOB  *Data;
  UINTN                     HobSize;
  UINTN                     Need;

  GuidHob = GetFirstGuidHob (&gUefiPayloadPciResourceHandoffHobGuid);
  if (GuidHob == NULL) {
    DEBUG ((DEBUG_ERROR, "FATAL: PCI_RESOURCE_HANDOFF requires a 0x004d table\n"));
    ASSERT (FALSE);
    return EFI_DEVICE_ERROR;
  }

  Data    = (PCI_RESOURCE_HANDOFF_HOB *)GET_GUID_HOB_DATA (GuidHob);
  HobSize = GET_GUID_HOB_DATA_SIZE (GuidHob);
  Need    = sizeof (*Data) +
            (Data->RootCount * sizeof (struct cb_pci_root)) +
            (Data->FunctionCount * sizeof (struct cb_pci_function));
  if ((Data->RootCount == 0) || (HobSize < Need)) {
    DEBUG ((DEBUG_ERROR, "PCI resource handoff HOB is truncated\n"));
    return EFI_DEVICE_ERROR;
  }

  *Hob       = Data;
  *Roots     = (struct cb_pci_root *)(Data + 1);
  *Functions = (struct cb_pci_function *)(*Roots + Data->RootCount);
  return EFI_SUCCESS;
}

STATIC
struct cb_pci_function *
FindBridgeForBus (
  IN struct cb_pci_function  *Functions,
  IN UINT32                  Count,
  IN UINT16                  Segment,
  IN UINT8                   Bus
  )
{
  UINT32                  Index;
  UINT64                  Address;
  UINT8                   Secondary;
  UINT8                   Subordinate;
  struct cb_pci_function  *Best;
  UINT8                   BestSecondary;

  Best          = NULL;
  BestSecondary = 0;

  for (Index = 0; Index < Count; Index++) {
    if ((Functions[Index].segment != Segment) ||
        (Functions[Index].header_type != HEADER_TYPE_PCI_TO_PCI_BRIDGE))
    {
      continue;
    }

    Address     = PciAddr (Segment, Functions[Index].bus, Functions[Index].devfn, 0);
    Secondary   = PciSegmentRead8 (Address + PCI_BRIDGE_SECONDARY_BUS_REGISTER_OFFSET);
    Subordinate = PciSegmentRead8 (Address + PCI_BRIDGE_SUBORDINATE_BUS_REGISTER_OFFSET);
    if ((Bus < Secondary) || (Bus > Subordinate)) {
      continue;
    }

    if ((Best == NULL) || (Secondary >= BestSecondary)) {
      Best          = &Functions[Index];
      BestSecondary = Secondary;
    }
  }

  return Best;
}

STATIC
UINT16
MaxDevFnOnBus (
  IN struct cb_pci_function  *Functions,
  IN UINT32                  Count,
  IN UINT16                  Segment,
  IN UINT8                   Bus
  )
{
  struct cb_pci_function   *Bridge;
  UINT64                   Address;
  UINT16                   Pcie;
  PCI_REG_PCIE_CAPABILITY  Capability;

  Bridge = FindBridgeForBus (Functions, Count, Segment, Bus);
  if (Bridge == NULL) {
    return (UINT16)((PCI_MAX_DEVICE * 8) + PCI_MAX_FUNC);
  }

  Address = PciAddr (Segment, Bridge->bus, Bridge->devfn, 0);
  Pcie    = FindPcieCap (Address, EFI_PCI_CAPABILITY_ID_PCIEXP);
  if (Pcie == 0) {
    return (UINT16)((PCI_MAX_DEVICE * 8) + PCI_MAX_FUNC);
  }

  Capability.Uint16 = PciSegmentRead16 (Address + Pcie + 2);
  if ((Capability.Bits.DevicePortType != PCIE_DEVICE_PORT_TYPE_ROOT_PORT) &&
      (Capability.Bits.DevicePortType != PCIE_DEVICE_PORT_TYPE_DOWNSTREAM_PORT))
  {
    return (UINT16)((PCI_MAX_DEVICE * 8) + PCI_MAX_FUNC);
  }

  //
  // A PCIe link has one downstream device while ARI Forwarding is clear.
  // Scanning devices 1-31 aliases that endpoint on some root ports.
  //
  return PCI_MAX_FUNC;
}

STATIC
EFI_STATUS
VerifyHandoffTable (
  VOID
  )
{
  EFI_STATUS                Status;
  PCI_RESOURCE_HANDOFF_HOB  *Hob;
  struct cb_pci_root        *Roots;
  struct cb_pci_function    *Functions;
  UINT32                    Index;

  Status = GetHandoffHob (&Hob, &Roots, &Functions);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  for (Index = 0; Index < Hob->FunctionCount; Index++) {
    Status = VerifyFunction (&Functions[Index]);
    if (EFI_ERROR (Status)) {
      return Status;
    }
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EnumerateRoot (
  IN EFI_HANDLE  Controller
  )
{
  EFI_STATUS                       Status;
  PCI_RESOURCE_HANDOFF_HOB         *Hob;
  struct cb_pci_root               *Roots;
  struct cb_pci_function           *Functions;
  struct cb_pci_root               *Root;
  EFI_PCI_ROOT_BRIDGE_IO_PROTOCOL  *RootIo;
  EFI_DEVICE_PATH_PROTOCOL         *RootPath;
  UINT32                           Index;
  UINT8                            Bus;
  UINT16                           DevFn;
  UINT16                           MaxDevFn;
  UINT16                           Vendor;
  UINT16                           DeviceId;
  PCI_HANDOFF_DEVICE               *PciDev;
  EFI_HANDLE                       Handle;
  UINTN                            BarIndex;

  Status = GetHandoffHob (&Hob, &Roots, &Functions);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = gBS->HandleProtocol (Controller, &gEfiPciRootBridgeIoProtocolGuid, (VOID **)&RootIo);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = gBS->HandleProtocol (Controller, &gEfiDevicePathProtocolGuid, (VOID **)&RootPath);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Root = NULL;
  for (Index = 0; Index < Hob->RootCount; Index++) {
    if (Roots[Index].segment == RootIo->SegmentNumber) {
      Root = &Roots[Index];
      break;
    }
  }

  if (Root == NULL) {
    DEBUG ((DEBUG_ERROR, "PCI handoff has no root for segment %u\n", RootIo->SegmentNumber));
    return EFI_DEVICE_ERROR;
  }

  for (Bus = Root->bus_start; Bus <= Root->bus_end; Bus++) {
    MaxDevFn = MaxDevFnOnBus (Functions, Hob->FunctionCount, Root->segment, Bus);
    for (DevFn = 0; DevFn <= MaxDevFn; DevFn++) {
      Vendor = PciSegmentRead16 (PciAddr (Root->segment, Bus, DevFn, 0));
      if (Vendor == 0xFFFF) {
        if ((DevFn & 7) == 0) {
          DevFn = (UINT16)(DevFn + 7);
        }

        continue;
      }

      if (!FunctionInTable (Functions, Hob->FunctionCount, Root->segment, Bus, DevFn)) {
        DeviceId = PciSegmentRead16 (PciAddr (Root->segment, Bus, DevFn, 2));
        DEBUG ((
          DEBUG_ERROR,
          "Ignoring extra PCI function %02x:%02x.%x %04x:%04x\n",
          Bus,
          DevFn >> 3,
          DevFn & 7,
          Vendor,
          DeviceId
          ));
      }
    }
  }

  for (Index = 0; Index < Hob->FunctionCount; Index++) {
    if ((Functions[Index].segment != Root->segment) ||
        (Functions[Index].bus < Root->bus_start) ||
        (Functions[Index].bus > Root->bus_end))
    {
      continue;
    }

    PrepareBridgeAri (&Functions[Index]);
    PrepareSriov (&Functions[Index]);
  }

  for (Index = 0; Index < Hob->FunctionCount; Index++) {
    if ((Functions[Index].segment != Root->segment) ||
        (Functions[Index].bus < Root->bus_start) ||
        (Functions[Index].bus > Root->bus_end))
    {
      continue;
    }

    PciDev = AllocateZeroPool (sizeof (*PciDev));
    if (PciDev == NULL) {
      return EFI_OUT_OF_RESOURCES;
    }

    PciDev->Signature    = PCI_HANDOFF_SIGNATURE;
    PciDev->RootBridgeIo = RootIo;
    PciDev->Segment      = Functions[Index].segment;
    PciDev->Bus          = Functions[Index].bus;
    PciDev->Device       = Functions[Index].devfn >> 3;
    PciDev->Function     = Functions[Index].devfn & 7;
    PciDev->HeaderType   = Functions[Index].header_type;
    for (BarIndex = 0; BarIndex < CB_PCI_HANDOFF_MAX_BARS; BarIndex++) {
      PciDev->Bar[BarIndex] = Functions[Index].bar[BarIndex];
    }

    PciDev->Rom        = Functions[Index].rom;
    PciDev->DevicePath = CreateDevicePath (
                           RootPath,
                           Roots,
                           Hob->RootCount,
                           Functions,
                           Hob->FunctionCount,
                           &Functions[Index]
                           );
    if (PciDev->DevicePath == NULL) {
      FreePool (PciDev);
      return EFI_DEVICE_ERROR;
    }

    LoadOptionRom (PciDev, &Functions[Index]);
    InitializePciIoInstance (PciDev);

    Handle = NULL;
    Status = gBS->InstallMultipleProtocolInterfaces (
                    &Handle,
                    &gEfiPciIoProtocolGuid,
                    &PciDev->PciIo,
                    &gEfiDevicePathProtocolGuid,
                    PciDev->DevicePath,
                    NULL
                    );
    if (EFI_ERROR (Status)) {
      return Status;
    }

    PciDev->Handle = Handle;
  }

  return gBS->InstallProtocolInterface (
                &RootIo->ParentHandle,
                &gEfiPciEnumerationCompleteProtocolGuid,
                EFI_NATIVE_INTERFACE,
                NULL
                );
}

EFI_STATUS
EFIAPI
PciHandoffSupported (
  IN EFI_DRIVER_BINDING_PROTOCOL  *This,
  IN EFI_HANDLE                   Controller,
  IN EFI_DEVICE_PATH_PROTOCOL     *RemainingDevicePath
  )
{
  EFI_STATUS                       Status;
  EFI_PCI_ROOT_BRIDGE_IO_PROTOCOL  *RootIo;

  Status = gBS->OpenProtocol (
                  Controller,
                  &gEfiPciRootBridgeIoProtocolGuid,
                  (VOID **)&RootIo,
                  This->DriverBindingHandle,
                  Controller,
                  EFI_OPEN_PROTOCOL_BY_DRIVER
                  );
  if (EFI_ERROR (Status)) {
    return Status;
  }

  gBS->CloseProtocol (
         Controller,
         &gEfiPciRootBridgeIoProtocolGuid,
         This->DriverBindingHandle,
         Controller
         );
  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
PciHandoffStart (
  IN EFI_DRIVER_BINDING_PROTOCOL  *This,
  IN EFI_HANDLE                   Controller,
  IN EFI_DEVICE_PATH_PROTOCOL     *RemainingDevicePath
  )
{
  EFI_STATUS                       Status;
  EFI_PCI_ROOT_BRIDGE_IO_PROTOCOL  *RootIo;

  Status = gBS->OpenProtocol (
                  Controller,
                  &gEfiPciRootBridgeIoProtocolGuid,
                  (VOID **)&RootIo,
                  This->DriverBindingHandle,
                  Controller,
                  EFI_OPEN_PROTOCOL_BY_DRIVER
                  );
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if (!mVerified) {
    Status = VerifyHandoffTable ();
    if (EFI_ERROR (Status)) {
      gBS->CloseProtocol (
             Controller,
             &gEfiPciRootBridgeIoProtocolGuid,
             This->DriverBindingHandle,
             Controller
             );
      return Status;
    }

    mVerified = TRUE;
  }

  Status = EnumerateRoot (Controller);
  if (EFI_ERROR (Status)) {
    gBS->CloseProtocol (
           Controller,
           &gEfiPciRootBridgeIoProtocolGuid,
           This->DriverBindingHandle,
           Controller
           );
    return Status;
  }

  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
PciHandoffStop (
  IN EFI_DRIVER_BINDING_PROTOCOL  *This,
  IN EFI_HANDLE                   Controller,
  IN UINTN                        NumberOfChildren,
  IN EFI_HANDLE                   *ChildHandleBuffer
  )
{
  gBS->CloseProtocol (
         Controller,
         &gEfiPciRootBridgeIoProtocolGuid,
         This->DriverBindingHandle,
         Controller
         );
  return EFI_SUCCESS;
}

EFI_STATUS
EFIAPI
PciHandoffEntryPoint (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  return EfiLibInstallDriverBinding (ImageHandle, SystemTable, &mPciHandoffDriverBinding, ImageHandle);
}

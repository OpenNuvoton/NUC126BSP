Windows Test Tool
=================

DESCRIPTION
-----------
The Windows test tool for this sample is located in the BSP directory:

  BSP/Utilities/HIDTransferTest/

This tool is used to verify HID transfer functionality between the host PC
and the NUC126 device running the USBD_HID_Transfer_and_Keyboard firmware.

USAGE
-----
To run the test matching the firmware configuration (PID 0x5020, 2048-byte page size, 4 test pages):

  HIDTransferTest.exe -pid 0x5020 -pagesize 2048 -pages 4

The page size and page count must match PAGE_SIZE (2048) and TEST_PAGES (4) used by the firmware.

For full usage information, refer to:

  BSP/Utilities/HIDTransferTest/README.md

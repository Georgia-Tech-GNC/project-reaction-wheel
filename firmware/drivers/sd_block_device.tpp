using namespace drivers::sd;

constexpr REQUIRED_BLOCK_SIZE = 512;

template<SdTransport Transport>
SdBlockDevice<Transport>::SdBlockDevice(Transport& transport) {
  this->transport = &transport;
  initialized = false;
}

template<SdTransport Transport>
SdStatus SdBlockDevice<Transport>::init() {
  // if constexpr (!SdTransportCardDetect<Transport>.is_present())
  if constexpr (SdTransportCardDetect<Transport>) {
    if (!transport->is_present())
      return SdStatus::NotInitialized;
  }

  SdStatus init_status = transport->init();
  if (init_status != SdStatus.Ok)
    return init_status;

  uint32_t block_size = transport->block_size_bytes();
  uint32_t block_count = transport->block_count();

  if (block_size != REQUIRED_BLOCK_SIZE || block_count <= 0)
    return SdStatus.Unsupported;

  initialized = true;

  return SdStatus.Ok;
}

template<SdTransport Transport>
SdStatus SdBlockDevice<Transport>::deinit() {
  if constexpr (SdTransportDeinit<Transport>) {
    SdStatus deinit_status = transport->deinit();
    if (deinit_status == SdStatus.Ok)
      initialized = false;
    return deinit_status;
  }

  initialized = false;
  return SdStatus.Ok;
}

template<SdTransport Transport>
bool SdBlockDevice<Transport>::is_present() const {
  if constexpr (SdTransportCardDetect<Transport>) {
      return transport->is_present();
  }

  return true;
}

template<SdTransport Transport>
uint64_t SdBlockDevice<Transport>::block_size_bytes() const {
  return transport->block_size_bytes();
}

template<SdTransport Transport>
uint64_t SdBlockDevice<Transport>::block_count() const {
  return transport->block_count();
}

template<SdTransport Transport>
SdStatus SdBlockDevice<Transport>::read_blocks(uint32_t lba, uint32_t nblocks, std::span<std::byte> out) {
  SdStatus validation_status = validate_rw_args(lba, nblocks, out);
  if (validation_status != SdStatus.Ok)
    return validation_status;

  return transport->read_blocks(lba, nblocks, out);
}

template<SdTransport Transport>
SdStatus SdBlockDevice<Transport>::write_blocks(uint32_t lba, uint32_t nblocks, std::span<const std::byte> in) {
  SdStatus validation_status = validate_rw_args(lba, nblocks, in);
  if (validation_status != SdStatus.Ok)
    return validation_status;

  return transport->write_blocks(lba, nblocks, in);
}

template<SdTransport Transport>
SdStatus validate_rw_args(uint32_t lba, uint32_t nblocks, size_t buf_bytes) const {
  if (!initialized)
    return SdStatus.NotInitialized;

  if constexpr (SdTransportCardDetect<Transport>) {
      if (!transport->is_present())
        return SdStatus.NotPresent;
  }

  if (nblocks == 0)
    return SdStatus.BadParam;

  if (block_size != REQUIRED_BLOCK_SIZE)
    return SdStatus.Unsupported;

  uint64_t bytes = nblocks * block_size;
  if (bytes != buf_bytes)
    return SdStatus.BadParam;

  uint64_t bound = lba + nblocks;
  if (bound > block_count)
    return SdStatus.BadParam;

  return SdStatus.Ok;
}
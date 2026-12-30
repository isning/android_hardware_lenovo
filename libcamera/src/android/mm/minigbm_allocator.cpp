// Copyright 2024 The ChromiumOS Authors
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#include "minigbm_allocator.h"

#include <fcntl.h>
#include <gbm.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <libcamera/base/log.h>

#if HAVE_ANDROID_OS
#include <minigbm_helpers.h>
#else
#include <minigbm/minigbm_helpers.h>
#endif
#include <memory>
#include <sys/mman.h>
#include <utility>

#include "allocator.h"

#define CHECK(...)
#define CHECK_NE(...)
#define CHECK_LT(...)

using namespace libcamera;

LOG_DECLARE_CATEGORY(HAL)

namespace crosLibcamera {

namespace {

uint32_t SyncTypeToGbmTransferFlag(SyncType sync_type)
{
	switch (sync_type) {
	case SyncType::kSyncRead:
		return GBM_BO_TRANSFER_READ;
	case SyncType::kSyncWrite:
		return GBM_BO_TRANSFER_WRITE;
	case SyncType::kSyncReadWrite:
		return GBM_BO_TRANSFER_READ_WRITE;
	}
}

} // namespace

MinigbmAllocator::BufferObject::BufferObject(struct gbm_bo *bo,
					     uint32_t gbm_flags)
	: bo_(bo)
{
	CHECK_NE(bo_, nullptr);

	desc_ = {
		.drm_format = gbm_bo_get_format(bo_),
		.width = static_cast<int>(gbm_bo_get_width(bo_)),
		.height = static_cast<int>(gbm_bo_get_height(bo_)),
		.gbm_flags = gbm_flags,
		.num_planes = gbm_bo_get_plane_count(bo_),
		.format_modifier = gbm_bo_get_modifier(bo_),
	};
	for (int i = 0; i < desc_.num_planes; ++i) {
		desc_.planes[i] = {
			.size = static_cast<int>(gbm_bo_get_plane_size(bo_, i)),
			.offset = static_cast<int>(gbm_bo_get_offset(bo_, i)),
			// Should this be per-plane?
			.pixel_stride = static_cast<int>(gbm_bo_get_bpp(bo_)),
			.row_stride = static_cast<int>(gbm_bo_get_stride_for_plane(bo_, i)),
		};
	}
}

MinigbmAllocator::BufferObject::BufferObject(BufferObject &&other)
{
	(*this) = std::move(other);
}

MinigbmAllocator::BufferObject &MinigbmAllocator::BufferObject::operator=(
	BufferObject &&other)
{
	if (this != &other) {
		Invalidate();
		this->bo_ = other.bo_;
		this->plane_data_ = other.plane_data_;
		this->desc_ = other.desc_;
		other.bo_ = nullptr;
		for (int i = 0; i < kMaxPlanes; ++i) {
			other.plane_data_[i] = { .map_data = nullptr, .addr = nullptr };
		}
		other.desc_ = BufferDescriptor();
	}
	return *this;
}

MinigbmAllocator::BufferObject::~BufferObject()
{
	Invalidate();
}

BufferDescriptor MinigbmAllocator::BufferObject::Describe() const
{
	return desc_;
}

bool MinigbmAllocator::BufferObject::BeginCpuAccess(SyncType sync_type,
						    int plane)
{
	CHECK_NE(bo_, nullptr);
	CHECK_LT(plane, desc_.num_planes);
	if (IsMapped(plane)) {
		Unmap(plane);
	}
	return MapInternal(sync_type, plane);
}

bool MinigbmAllocator::BufferObject::EndCpuAccess(SyncType sync_type,
						  int plane)
{
	CHECK_NE(bo_, nullptr);
	CHECK_LT(plane, desc_.num_planes);
	if (IsMapped(plane)) {
		Unmap(plane);
		return MapInternal(sync_type, plane);
	}
	return true;
}

bool MinigbmAllocator::BufferObject::Map(int plane)
{
	CHECK_NE(bo_, nullptr);
	CHECK_LT(plane, desc_.num_planes);
	return MapInternal(SyncType::kSyncReadWrite, plane);
}

void MinigbmAllocator::BufferObject::Unmap(int plane)
{
	CHECK_NE(bo_, nullptr);
	CHECK_LT(plane, desc_.num_planes);
	UnmapInternal(plane);
}

int MinigbmAllocator::BufferObject::GetPlaneFd(int plane) const
{
	CHECK_NE(bo_, nullptr);
	CHECK_LT(plane, desc_.num_planes);
	return gbm_bo_get_plane_fd(bo_, plane);
}

void *MinigbmAllocator::BufferObject::GetPlaneAddr(int plane) const
{
	CHECK_NE(bo_, nullptr);
	CHECK_LT(plane, desc_.num_planes);
	if (!IsMapped(plane)) {
		LOG(HAL, Error) << "Buffer 0x" << std::hex << GetId() << " is not mapped";
		return nullptr;
	}
	return plane_data_[plane].addr;
}

uint64_t MinigbmAllocator::BufferObject::GetId() const
{
	CHECK_NE(bo_, nullptr);
	return reinterpret_cast<uint64_t>(bo_);
}

bool MinigbmAllocator::BufferObject::MapInternal(SyncType sync_type,
						 int plane)
{
	if (IsMapped(plane)) {
		return true;
	}
	uint32_t stride = 0;
	void *addr =
		gbm_bo_map2(bo_, 0, 0, gbm_bo_get_width(bo_), gbm_bo_get_height(bo_),
			    SyncTypeToGbmTransferFlag(sync_type), &stride,
			    &plane_data_[plane].map_data, plane);
	if (addr == MAP_FAILED) {
		LOG(HAL, Error) << "Failed to map buffer";
		plane_data_[plane].map_data = nullptr;
		return false;
	}
	plane_data_[plane].addr = addr;
	return true;
}

void MinigbmAllocator::BufferObject::UnmapInternal(int plane)
{
	if (!IsMapped(plane)) {
		return;
	}
	if (plane_data_[plane].map_data) {
		gbm_bo_unmap(bo_, plane_data_[plane].map_data);
	}
	plane_data_[plane].map_data = nullptr;
	plane_data_[plane].addr = nullptr;
}

bool MinigbmAllocator::BufferObject::IsMapped(int plane) const
{
	CHECK_NE(bo_, nullptr);
	CHECK_LT(plane, desc_.num_planes);
	return plane_data_[plane].map_data != nullptr &&
	       plane_data_[plane].addr != nullptr;
}

void MinigbmAllocator::BufferObject::Invalidate()
{
	if (bo_) {
		for (size_t i = 0; i < desc_.num_planes; ++i) {
			Unmap(i);
		}
		gbm_bo_destroy(bo_);
		bo_ = nullptr;
	}
}

MinigbmAllocator::MinigbmAllocator(struct gbm_device *gbm_device)
	: gbm_device_(gbm_device)
{
	CHECK(gbm_device_);
}

MinigbmAllocator::~MinigbmAllocator()
{
	close(gbm_device_get_fd(gbm_device_));
	gbm_device_destroy(gbm_device_);
}

std::unique_ptr<Allocator::BufferObject> MinigbmAllocator::CreateBo(
	int width, int height, uint32_t drm_format, uint32_t gbm_flags)
{
	return std::make_unique<BufferObject>(
		gbm_bo_create(gbm_device_, width, height, drm_format, gbm_flags),
		gbm_flags);
}

std::unique_ptr<Allocator::BufferObject> MinigbmAllocator::ImportBo(
	const ImportData &data)
{
	auto &desc = data.desc;
	struct gbm_import_fd_modifier_data import_data = {
		.width = static_cast<uint32_t>(desc.width),
		.height = static_cast<uint32_t>(desc.height),
		.format = desc.drm_format,
		.num_fds = static_cast<uint32_t>(desc.num_planes),
		.modifier = desc.format_modifier,
	};
	for (size_t i = 0; i < desc.num_planes; ++i) {
		import_data.fds[i] = data.plane_fd[i];
		import_data.strides[i] = desc.planes[i].row_stride;
		import_data.offsets[i] = desc.planes[i].offset;
	}
	return std::make_unique<BufferObject>(
		gbm_bo_import(gbm_device_, GBM_BO_IMPORT_FD_MODIFIER, &import_data,
			      desc.gbm_flags),
		desc.gbm_flags);
}

bool MinigbmAllocator::IsFormatSupported(uint32_t drm_format,
					 uint32_t gbm_flags)
{
	return gbm_device_is_format_supported(gbm_device_, drm_format, gbm_flags);
}

class DmaHeapAllocator : public Allocator
{
public:
	class BufferObject : public Allocator::BufferObject
	{
	public:
		BufferObject(const BufferDescriptor &desc, const int fds[kMaxPlanes])
			: desc_(desc)
		{
			for (int i = 0; i < kMaxPlanes; ++i) {
				fds_[i] = (i < desc_.num_planes) ? fds[i] : -1;
				map_base_[i] = MAP_FAILED;
				map_len_[i] = 0;
				plane_addr_[i] = nullptr;
			}
		}

		~BufferObject() override
		{
			for (int i = 0; i < desc_.num_planes; ++i) {
				Unmap(i);
				if (fds_[i] >= 0) {
					::close(fds_[i]);
					fds_[i] = -1;
				}
			}
		}

		BufferDescriptor Describe() const override { return desc_; }

		bool BeginCpuAccess(SyncType sync_type, int plane) override
		{
			if (plane < 0 || plane >= desc_.num_planes || fds_[plane] < 0)
				return false;
			struct dma_buf_sync sync = {
				.flags = DMA_BUF_SYNC_START | SyncFlags(sync_type),
			};
			::ioctl(fds_[plane], DMA_BUF_IOCTL_SYNC, &sync);
			return true;
		}

		bool EndCpuAccess(SyncType sync_type, int plane) override
		{
			if (plane < 0 || plane >= desc_.num_planes || fds_[plane] < 0)
				return false;
			struct dma_buf_sync sync = {
				.flags = DMA_BUF_SYNC_END | SyncFlags(sync_type),
			};
			::ioctl(fds_[plane], DMA_BUF_IOCTL_SYNC, &sync);
			return true;
		}

		bool Map(int plane) override
		{
			if (plane < 0 || plane >= desc_.num_planes || fds_[plane] < 0)
				return false;
			if (map_base_[plane] != MAP_FAILED && plane_addr_[plane] != nullptr)
				return true;
			off_t len = ::lseek(fds_[plane], 0, SEEK_END);
			if (len > 0)
				::lseek(fds_[plane], 0, SEEK_SET);
			size_t minLen = static_cast<size_t>(desc_.planes[plane].offset) +
					static_cast<size_t>(desc_.planes[plane].size);
			size_t mapLen = (len > 0 && static_cast<size_t>(len) >= minLen)
						? static_cast<size_t>(len)
						: minLen;
			if (mapLen == 0)
				return false;
			void *base = ::mmap(nullptr, mapLen, PROT_READ | PROT_WRITE,
					    MAP_SHARED, fds_[plane], 0);
			if (base == MAP_FAILED) {
				LOG(HAL, Error) << "DmaHeapAllocator mmap failed: "
						<< strerror(errno);
				return false;
			}
			map_base_[plane] = base;
			map_len_[plane] = mapLen;
			plane_addr_[plane] = static_cast<uint8_t *>(base) +
					     desc_.planes[plane].offset;
			return true;
		}

		void Unmap(int plane) override
		{
			if (plane < 0 || plane >= kMaxPlanes)
				return;
			if (map_base_[plane] != MAP_FAILED && map_len_[plane] > 0)
				::munmap(map_base_[plane], map_len_[plane]);
			map_base_[plane] = MAP_FAILED;
			map_len_[plane] = 0;
			plane_addr_[plane] = nullptr;
		}

		int GetPlaneFd(int plane) const override
		{
			if (plane < 0 || plane >= desc_.num_planes || fds_[plane] < 0)
				return -1;
			return ::dup(fds_[plane]);
		}

		void *GetPlaneAddr(int plane) const override
		{
			if (plane < 0 || plane >= desc_.num_planes)
				return nullptr;
			return plane_addr_[plane];
		}

		uint64_t GetId() const override
		{
			return reinterpret_cast<uint64_t>(this);
		}

	private:
		static uint64_t SyncFlags(SyncType sync_type)
		{
			switch (sync_type) {
			case SyncType::kSyncRead:
				return DMA_BUF_SYNC_READ;
			case SyncType::kSyncWrite:
				return DMA_BUF_SYNC_WRITE;
			case SyncType::kSyncReadWrite:
				return DMA_BUF_SYNC_RW;
			}
			return DMA_BUF_SYNC_RW;
		}

		BufferDescriptor desc_;
		int fds_[kMaxPlanes];
		void *map_base_[kMaxPlanes];
		size_t map_len_[kMaxPlanes];
		void *plane_addr_[kMaxPlanes];
	};

	DmaHeapAllocator()
	{
		heap_fd_ = ::open("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC);
	}

	~DmaHeapAllocator() override
	{
		if (heap_fd_ >= 0)
			::close(heap_fd_);
	}

	bool valid() const { return heap_fd_ >= 0; }

	static int AlignUp(int v, int a) { return (v + a - 1) & ~(a - 1); }

	std::unique_ptr<Allocator::BufferObject> CreateBo(
		int width, int height, uint32_t drm_format, uint32_t gbm_flags) override
	{
		if (heap_fd_ < 0 || width <= 0 || height <= 0)
			return nullptr;

		BufferDescriptor desc = {
			.drm_format = drm_format,
			.width = width,
			.height = height,
			.gbm_flags = gbm_flags,
			.num_planes = 1,
			.format_modifier = DRM_FORMAT_MOD_LINEAR,
		};

		size_t totalSize = 0;
		if (drm_format == DRM_FORMAT_NV12 || drm_format == DRM_FORMAT_NV21) {
			int stride = AlignUp(width, 128);
			int alignedH = AlignUp(height, 2);
			desc.num_planes = 2;
			desc.planes[0] = { .size = stride * alignedH, .offset = 0, .pixel_stride = 1, .row_stride = stride };
			desc.planes[1] = { .size = stride * (alignedH / 2), .offset = stride * alignedH, .pixel_stride = 2, .row_stride = stride };
			totalSize = static_cast<size_t>(desc.planes[0].size + desc.planes[1].size);
		} else if (drm_format == DRM_FORMAT_YUV420 || drm_format == DRM_FORMAT_YVU420) {
			int strideY = AlignUp(width, 128);
			int strideC = AlignUp((width + 1) / 2, 64);
			int alignedH = AlignUp(height, 2);
			int sizeY = strideY * alignedH;
			int sizeC = strideC * (alignedH / 2);
			desc.num_planes = 3;
			desc.planes[0] = { .size = sizeY, .offset = 0, .pixel_stride = 1, .row_stride = strideY };
			desc.planes[1] = { .size = sizeC, .offset = sizeY, .pixel_stride = 1, .row_stride = strideC };
			desc.planes[2] = { .size = sizeC, .offset = sizeY + sizeC, .pixel_stride = 1, .row_stride = strideC };
			totalSize = static_cast<size_t>(sizeY + 2 * sizeC);
		} else if (drm_format == DRM_FORMAT_P010) {
			int stride = AlignUp(width * 2, 64);
			int alignedH = AlignUp(height, 2);
			desc.num_planes = 2;
			desc.planes[0] = { .size = stride * alignedH, .offset = 0, .pixel_stride = 2, .row_stride = stride };
			desc.planes[1] = { .size = stride * (alignedH / 2), .offset = stride * alignedH, .pixel_stride = 4, .row_stride = stride };
			totalSize = static_cast<size_t>(desc.planes[0].size + desc.planes[1].size);
		} else {
			int bpp = 4;
			if (drm_format == DRM_FORMAT_R8)
				bpp = 1;
			else if (drm_format == DRM_FORMAT_YUYV || drm_format == DRM_FORMAT_RGB565)
				bpp = 2;
			int stride = (drm_format == DRM_FORMAT_R8 && height == 1)
					     ? width
					     : AlignUp(width * bpp, 64);
			desc.num_planes = 1;
			desc.planes[0] = { .size = stride * height, .offset = 0, .pixel_stride = bpp, .row_stride = stride };
			totalSize = static_cast<size_t>(stride) * static_cast<size_t>(height);
		}

		struct dma_heap_allocation_data alloc = {
			.len = totalSize,
			.fd = 0,
			.fd_flags = O_RDWR | O_CLOEXEC,
			.heap_flags = 0,
		};
		if (::ioctl(heap_fd_, DMA_HEAP_IOCTL_ALLOC, &alloc) < 0) {
			LOG(HAL, Error) << "DmaHeapAllocator alloc failed: " << strerror(errno);
			return nullptr;
		}

		int fds[kMaxPlanes] = { -1, -1, -1, -1 };
		fds[0] = static_cast<int>(alloc.fd);
		for (int i = 1; i < desc.num_planes; ++i) {
			fds[i] = ::dup(fds[0]);
			if (fds[i] < 0) {
				for (int j = 0; j < i; ++j)
					::close(fds[j]);
				return nullptr;
			}
		}
		return std::make_unique<BufferObject>(desc, fds);
	}

	std::unique_ptr<Allocator::BufferObject> ImportBo(const ImportData &data) override
	{
		BufferDescriptor desc = data.desc;
		if (desc.num_planes <= 0 || desc.num_planes > kMaxPlanes)
			return nullptr;

		int fds[kMaxPlanes] = { -1, -1, -1, -1 };
		for (int i = 0; i < desc.num_planes; ++i) {
			if (data.plane_fd[i] < 0) {
				for (int j = 0; j < i; ++j)
					::close(fds[j]);
				return nullptr;
			}
			fds[i] = ::dup(data.plane_fd[i]);
			if (fds[i] < 0) {
				for (int j = 0; j < i; ++j)
					::close(fds[j]);
				return nullptr;
			}
			int vSub = ((desc.drm_format == DRM_FORMAT_NV12 ||
				     desc.drm_format == DRM_FORMAT_NV21 ||
				     desc.drm_format == DRM_FORMAT_P010 ||
				     desc.drm_format == DRM_FORMAT_YUV420 ||
				     desc.drm_format == DRM_FORMAT_YVU420) && i > 0) ? 2 : 1;
			if (desc.planes[i].size <= 0) {
				int planeH = (desc.height + vSub - 1) / vSub;
				desc.planes[i].size = desc.planes[i].row_stride * planeH;
			}
		}
		return std::make_unique<BufferObject>(desc, fds);
	}

	bool IsFormatSupported(uint32_t drm_format, [[maybe_unused]] uint32_t gbm_flags) override
	{
		switch (drm_format) {
		case DRM_FORMAT_R8:
		case DRM_FORMAT_NV12:
		case DRM_FORMAT_NV21:
		case DRM_FORMAT_YUV420:
		case DRM_FORMAT_YVU420:
		case DRM_FORMAT_P010:
		case DRM_FORMAT_ABGR8888:
		case DRM_FORMAT_XBGR8888:
		case DRM_FORMAT_ARGB8888:
		case DRM_FORMAT_YUYV:
			return true;
		default:
			return false;
		}
	}

private:
	int heap_fd_ = -1;
};

std::unique_ptr<Allocator> CreateMinigbmAllocator()
{
	auto dmaHeapAlloc = std::make_unique<DmaHeapAllocator>();
	if (dmaHeapAlloc->valid()) {
		return dmaHeapAlloc;
	}
	int unused_fd = -1;
	struct gbm_device *gbm_device = minigbm_create_default_device(&unused_fd);
	if (!gbm_device) {
		LOG(HAL, Error) << "Minigbm not supported";
		return nullptr;
	}
	return std::make_unique<MinigbmAllocator>(gbm_device);
}

} // namespace crosLibcamera
